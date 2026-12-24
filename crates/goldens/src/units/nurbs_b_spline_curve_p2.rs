// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nurbs.b_spline_curve_p2`: `SmBSplineCurve` part 2 (bounding boxes,
//! joining, point and offset curves, canonical data, line / piecewise-C0 / degeneracy
//! queries, control point access and editing, weight matching, degree elevation,
//! parameter reversal, STEP interval adjustment, reading from a database stream).
//!
//! Ported from upstream
//! `source/SMLib/src/SmBSplineCurve.cpp`; checked against its golden. Rust: `solidcore::nurbs::b_spline_curve::p2`.
//!
//! A case is `this` (the curve a member op runs on: `dim`, `oob` and an optional
//! inline, `.smc`, interpolated or circle curve; without one the curve has no NURB),
//! absent for the static ops, plus `op` and its parameters. Interpolated and circle
//! inputs are built by the Rust side's `InterpolatePoints` / `CreateCircleSegment`
//! (bit-identical to upstream, see their units) and handed to both sides as inline
//! curves. Both sides produce the same flat record, split into keys by `to_output`:
//! `status` (`0` = `SM_SUCCESS`, else the `SmStatus`: `1001` `SM_ERR`, `1007`
//! `SM_ERR_INVALID_INPUT`; `-1` on the Rust side for an error upstream cannot
//! produce), the op's outputs, the state of a curve the op created (`new_*`), of the
//! segments of a join (`s<i>_*`) and of `this` after the op (`this_*`). A state is
//! `flags` (`dim oob borrowed knot_type form has_nurb`) and, with a NURB, `dims`
//! (`n p m`), `cpts` (x y z w as stored) and `u`.
//!
//! Cases whose Rust side reaches an unported callee are deferred: `IsLine` of rational
//! curves and of curves it cannot classify from the control points (`SmCurve::IsLine`,
//! unit `curve.curve_p5`), the bounding boxes of Bezier curves that reach it,
//! `CreateAnalyticCurve` of lines and rational quadratics (`SmLine`, `curve.line`;
//! `SmCurve::IsArc`), `IsDegenerate` and so `HasRepeatedEndControlPoints`
//! (`SmCurve::IsKindOf`,
//! `curve.curve_p2`), `GetMaxAnalyticDomain` (`SmCurve::IsClosed`, `curve.curve_p4`)
//! and `CreateSimpleOffset` (`SmCurve::IsArc`, `curve.curve_p5`; `EvaluateContinuity`,
//! `curve.curve_p2`). Every run has at least [`MIN_GENERATED`] generated cases.
//! Generated cases are drawn inside the routines' input contract ([`in_contract`]).

use std::fmt::Write as _;

use serde_json::Value;

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, CanonicalData, ControlPointForm, KnotType,
    NurbCircleParam,
};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `nurbs.b_spline_curve_p2` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

/// An inline curve: control points as stored (`[x, y, z, w]`), degree, knots.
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

/// Points interpolated by `InterpolatePoints` (open, chord length).
#[derive(Debug, Clone)]
struct InterpIn {
    pts: Vec<[f64; 3]>,
    deg: usize,
}

impl ::serde::Serialize for InterpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InterpIn", 2)?;
        __state.serialize_field("pts", &self.pts)?;
        __state.serialize_field("deg", &self.deg)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InterpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["pts", "deg"];
        let mut pts = None;
        let mut deg = None;
        for __entry in ::serde::de::fields(__content, "struct InterpIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                _ => {}
            }
        }
        Ok(InterpIn {
            pts: ::serde::de::required(pts, "pts")?,
            deg: ::serde::de::required(deg, "deg")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["pts", "deg"]))
    }
}

/// A quadratic circular arc (`CreateCircleSegment`) about +z.
#[derive(Debug, Clone)]
struct CircleIn {
    center: [f64; 3],
    radius: f64,
    a0: f64,
    a1: f64,
}

impl ::serde::Serialize for CircleIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CircleIn", 4)?;
        __state.serialize_field("center", &self.center)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("a0", &self.a0)?;
        __state.serialize_field("a1", &self.a1)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CircleIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["center", "radius", "a0", "a1"];
        let mut center = None;
        let mut radius = None;
        let mut a0 = None;
        let mut a1 = None;
        for __entry in ::serde::de::fields(__content, "struct CircleIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "center" => ::serde::de::set(&mut center, "center", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "a0" => ::serde::de::set(&mut a0, "a0", __value)?,
                "a1" => ::serde::de::set(&mut a1, "a1", __value)?,
                _ => {}
            }
        }
        Ok(CircleIn {
            center: ::serde::de::required(center, "center")?,
            radius: ::serde::de::required(radius, "radius")?,
            a0: a0.unwrap_or_default(),
            a1: a1.unwrap_or_else(full_turn),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["center", "radius", "a0", "a1"]))
    }
}

fn full_turn() -> f64 {
    360.0
}

/// A curve input.
#[derive(Debug, Clone)]
enum CrvIn {
    /// An upstream `.smc` file (absolute path after fixture expansion).
    File { smc: String },
    /// Built by interpolation.
    Interp { interp: InterpIn },
    /// A circular arc.
    Circle { circle: CircleIn },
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
            CrvIn::Interp { interp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("interp", interp)?;
                __state.end()
            }
            CrvIn::Circle { circle } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("circle", circle)?;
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
        fn __interp(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["interp"];
            let mut interp = None;
            for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Interp", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "interp" => ::serde::de::set(&mut interp, "interp", __value)?,
                    _ => {}
                }
            }
            Ok(CrvIn::Interp {
                interp: ::serde::de::required(interp, "interp")?,
            })
        }
        if let Ok(__value) = __interp(__content.clone()) {
            return Ok(__value);
        }
        fn __circle(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["circle"];
            let mut circle = None;
            for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Circle", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "circle" => ::serde::de::set(&mut circle, "circle", __value)?,
                    _ => {}
                }
            }
            Ok(CrvIn::Circle {
                circle: ::serde::de::required(circle, "circle")?,
            })
        }
        if let Ok(__value) = __circle(__content.clone()) {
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

/// A curve block; without `crv` the curve has no NURB.
#[derive(Debug, Clone)]
struct This {
    dim: u64,
    oob: bool,
    crv: Option<CrvIn>,
}

impl ::serde::Serialize for This {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("This", 2 + usize::from(!Option::is_none(&self.crv)))?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("oob", &self.oob)?;
        if !Option::is_none(&self.crv) {
            __state.serialize_field("crv", &self.crv)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for This {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "oob", "crv"];
        let mut dim = None;
        let mut oob = None;
        let mut crv = None;
        for __entry in ::serde::de::fields(__content, "struct This", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                _ => {}
            }
        }
        Ok(This {
            dim: ::serde::de::required(dim, "dim")?,
            oob: oob.unwrap_or_default(),
            crv: crv.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "oob", "crv"]))
    }
}

/// `SetCanonical` data.
#[derive(Debug, Clone)]
struct CanonIn {
    dim: u64,
    deg: usize,
    pts: Vec<[f64; 3]>,
    form: u8,
    knots: Vec<f64>,
    mults: Vec<usize>,
    kt: u8,
    weights: Option<Vec<f64>>,
    trim: Option<[f64; 2]>,
}

impl ::serde::Serialize for CanonIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CanonIn", 9)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("deg", &self.deg)?;
        __state.serialize_field("pts", &self.pts)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.serialize_field("mults", &self.mults)?;
        __state.serialize_field("kt", &self.kt)?;
        __state.serialize_field("weights", &self.weights)?;
        __state.serialize_field("trim", &self.trim)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CanonIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "deg", "pts", "form", "knots", "mults", "kt", "weights", "trim"];
        let mut dim = None;
        let mut deg = None;
        let mut pts = None;
        let mut form = None;
        let mut knots = None;
        let mut mults = None;
        let mut kt = None;
        let mut weights = None;
        let mut trim = None;
        for __entry in ::serde::de::fields(__content, "struct CanonIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                "mults" => ::serde::de::set(&mut mults, "mults", __value)?,
                "kt" => ::serde::de::set(&mut kt, "kt", __value)?,
                "weights" => ::serde::de::set(&mut weights, "weights", __value)?,
                "trim" => ::serde::de::set(&mut trim, "trim", __value)?,
                _ => {}
            }
        }
        Ok(CanonIn {
            dim: ::serde::de::required(dim, "dim")?,
            deg: ::serde::de::required(deg, "deg")?,
            pts: ::serde::de::required(pts, "pts")?,
            form: ::serde::de::required(form, "form")?,
            knots: ::serde::de::required(knots, "knots")?,
            mults: ::serde::de::required(mults, "mults")?,
            kt: ::serde::de::required(kt, "kt")?,
            weights: weights.unwrap_or_default(),
            trim: trim.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "deg", "pts", "form", "knots", "mults", "kt", "weights", "trim"]))
    }
}

/// A database stream: an upstream text file, or a header and values the runner
/// writes as ASCII lines or native binary.
#[derive(Debug, Clone)]
enum DbIn {
    /// An upstream text file (absolute path after fixture expansion), read as is.
    File { file: String },
    /// Header and values.
    Data(DbData),
}

impl ::serde::Serialize for DbIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DbIn::File { file } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("DbIn", 1)?;
                __state.serialize_field("file", file)?;
                __state.end()
            }
            DbIn::Data(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DbIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<DbIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["file"];
            let mut file = None;
            for __entry in ::serde::de::fields(__content, "struct variant DbIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "file" => ::serde::de::set(&mut file, "file", __value)?,
                    _ => {}
                }
            }
            Ok(DbIn::File {
                file: ::serde::de::required(file, "file")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __data(__content: ::serde::de::Content) -> ::std::result::Result<DbIn, ::serde::de::ContentError> {
            Ok(DbIn::Data(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __data(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("DbIn"))
    }
}

#[derive(Debug, Clone)]
struct DbData {
    n: i64,
    p: i16,
    rat: i16,
    dim: i16,
    kt: u64,
    form: u64,
    /// Control points (2 to 4 values each) then knots, in reading order.
    vals: Vec<f64>,
}

impl ::serde::Serialize for DbData {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("DbData", 7)?;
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

impl<'de> ::serde::Deserialize<'de> for DbData {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["n", "p", "rat", "dim", "kt", "form", "vals"];
        let mut n = None;
        let mut p = None;
        let mut rat = None;
        let mut dim = None;
        let mut kt = None;
        let mut form = None;
        let mut vals = None;
        for __entry in ::serde::de::fields(__content, "struct DbData", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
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
        Ok(DbData {
            n: ::serde::de::required(n, "n")?,
            p: ::serde::de::required(p, "p")?,
            rat: ::serde::de::required(rat, "rat")?,
            dim: ::serde::de::required(dim, "dim")?,
            kt: kt.unwrap_or_else(one),
            form: form.unwrap_or_else(six),
            vals: ::serde::de::required(vals, "vals")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["n", "p", "rat", "dim", "kt", "form", "vals"]))
    }
}

fn one() -> u64 {
    1
}

fn six() -> u64 {
    6
}

#[derive(Debug, Clone)]
enum OpIn {
    Intersector,
    BBox {
        a: f64,
        b: f64,
        normal: bool,
        pseudo: bool,
        polar: bool,
    },
    Analytic {
        a: f64,
        b: f64,
    },
    Join {
        segs: Vec<This>,
        senses: Option<Vec<bool>>,
    },
    Point {
        p: [f64; 3],
    },
    Offset {
        tol: f64,
        n: [f64; 3],
        d: f64,
        matched: bool,
    },
    Repeated {
        tol: f64,
    },
    Canonical,
    IsLine {
        ns: usize,
        tol: f64,
    },
    C0,
    Degenerate {
        tol: f64,
        ivl: Option<[f64; 2]>,
    },
    Expert {
        form: u8,
        start: usize,
        end: usize,
        stride: usize,
    },
    MaxDomain,
    Unique,
    Polygon {
        a: f64,
        b: f64,
    },
    Match {
        other: This,
    },
    Elevate {
        deg: usize,
    },
    Reverse {
        a: f64,
        b: f64,
    },
    SetCanonical {
        data: CanonIn,
    },
    SetCp {
        form: u8,
        index: usize,
        p: [f64; 3],
        w: f64,
    },
    Adjust {
        a: f64,
        b: f64,
    },
    ReadDb {
        dim: u64,
        binary: bool,
        version: u64,
        db: DbIn,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::Intersector => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"intersector")?;
                __state.end()
            }
            OpIn::BBox { a, b, normal, pseudo, polar } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"b_box")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("normal", normal)?;
                __state.serialize_field("pseudo", pseudo)?;
                __state.serialize_field("polar", polar)?;
                __state.end()
            }
            OpIn::Analytic { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"analytic")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::Join { segs, senses } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"join")?;
                __state.serialize_field("segs", segs)?;
                __state.serialize_field("senses", senses)?;
                __state.end()
            }
            OpIn::Point { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"point")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Offset { tol, n, d, matched } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"offset")?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("d", d)?;
                __state.serialize_field("matched", matched)?;
                __state.end()
            }
            OpIn::Repeated { tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"repeated")?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Canonical => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"canonical")?;
                __state.end()
            }
            OpIn::IsLine { ns, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"is_line")?;
                __state.serialize_field("ns", ns)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::C0 => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"c0")?;
                __state.end()
            }
            OpIn::Degenerate { tol, ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"degenerate")?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Expert { form, start, end, stride } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"expert")?;
                __state.serialize_field("form", form)?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.serialize_field("stride", stride)?;
                __state.end()
            }
            OpIn::MaxDomain => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"max_domain")?;
                __state.end()
            }
            OpIn::Unique => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"unique")?;
                __state.end()
            }
            OpIn::Polygon { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"polygon")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::Match { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"match")?;
                __state.serialize_field("other", other)?;
                __state.end()
            }
            OpIn::Elevate { deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"elevate")?;
                __state.serialize_field("deg", deg)?;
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
            OpIn::SetCanonical { data } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"set_canonical")?;
                __state.serialize_field("data", data)?;
                __state.end()
            }
            OpIn::SetCp { form, index, p, w } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"set_cp")?;
                __state.serialize_field("form", form)?;
                __state.serialize_field("index", index)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("w", w)?;
                __state.end()
            }
            OpIn::Adjust { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"adjust")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::ReadDb { dim, binary, version, db } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"read_db")?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("binary", binary)?;
                __state.serialize_field("version", version)?;
                __state.serialize_field("db", db)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["intersector", "b_box", "analytic", "join", "point", "offset", "repeated", "canonical", "is_line", "c0", "degenerate", "expert", "max_domain", "unique", "polygon", "match", "elevate", "reverse", "set_canonical", "set_cp", "adjust", "read_db"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "intersector" => Ok(OpIn::Intersector),
            "b_box" => {
                const __FIELDS: &[&str] = &["a", "b", "normal", "pseudo", "polar"];
                let mut a = None;
                let mut b = None;
                let mut normal = None;
                let mut pseudo = None;
                let mut polar = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::BBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                        "pseudo" => ::serde::de::set(&mut pseudo, "pseudo", __value)?,
                        "polar" => ::serde::de::set(&mut polar, "polar", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::BBox {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    normal: ::serde::de::required(normal, "normal")?,
                    pseudo: ::serde::de::required(pseudo, "pseudo")?,
                    polar: ::serde::de::required(polar, "polar")?,
                })
            }
            "analytic" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Analytic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Analytic {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "join" => {
                const __FIELDS: &[&str] = &["segs", "senses"];
                let mut segs = None;
                let mut senses = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Join", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "segs" => ::serde::de::set(&mut segs, "segs", __value)?,
                        "senses" => ::serde::de::set(&mut senses, "senses", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Join {
                    segs: ::serde::de::required(segs, "segs")?,
                    senses: senses.unwrap_or_default(),
                })
            }
            "point" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Point", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Point {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "offset" => {
                const __FIELDS: &[&str] = &["tol", "n", "d", "matched"];
                let mut tol = None;
                let mut n = None;
                let mut d = None;
                let mut matched = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Offset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        "matched" => ::serde::de::set(&mut matched, "matched", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Offset {
                    tol: ::serde::de::required(tol, "tol")?,
                    n: ::serde::de::required(n, "n")?,
                    d: ::serde::de::required(d, "d")?,
                    matched: matched.unwrap_or_default(),
                })
            }
            "repeated" => {
                const __FIELDS: &[&str] = &["tol"];
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Repeated", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Repeated {
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "canonical" => Ok(OpIn::Canonical),
            "is_line" => {
                const __FIELDS: &[&str] = &["ns", "tol"];
                let mut ns = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IsLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ns" => ::serde::de::set(&mut ns, "ns", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IsLine {
                    ns: ::serde::de::required(ns, "ns")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "c0" => Ok(OpIn::C0),
            "degenerate" => {
                const __FIELDS: &[&str] = &["tol", "ivl"];
                let mut tol = None;
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Degenerate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Degenerate {
                    tol: ::serde::de::required(tol, "tol")?,
                    ivl: ivl.unwrap_or_default(),
                })
            }
            "expert" => {
                const __FIELDS: &[&str] = &["form", "start", "end", "stride"];
                let mut form = None;
                let mut start = None;
                let mut end = None;
                let mut stride = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Expert", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "form" => ::serde::de::set(&mut form, "form", __value)?,
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        "stride" => ::serde::de::set(&mut stride, "stride", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Expert {
                    form: ::serde::de::required(form, "form")?,
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                    stride: ::serde::de::required(stride, "stride")?,
                })
            }
            "max_domain" => Ok(OpIn::MaxDomain),
            "unique" => Ok(OpIn::Unique),
            "polygon" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Polygon", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Polygon {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "match" => {
                const __FIELDS: &[&str] = &["other"];
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Match", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Match {
                    other: ::serde::de::required(other, "other")?,
                })
            }
            "elevate" => {
                const __FIELDS: &[&str] = &["deg"];
                let mut deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Elevate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Elevate {
                    deg: ::serde::de::required(deg, "deg")?,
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
            "set_canonical" => {
                const __FIELDS: &[&str] = &["data"];
                let mut data = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetCanonical", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "data" => ::serde::de::set(&mut data, "data", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetCanonical {
                    data: ::serde::de::required(data, "data")?,
                })
            }
            "set_cp" => {
                const __FIELDS: &[&str] = &["form", "index", "p", "w"];
                let mut form = None;
                let mut index = None;
                let mut p = None;
                let mut w = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetCp", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "form" => ::serde::de::set(&mut form, "form", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetCp {
                    form: ::serde::de::required(form, "form")?,
                    index: ::serde::de::required(index, "index")?,
                    p: ::serde::de::required(p, "p")?,
                    w: ::serde::de::required(w, "w")?,
                })
            }
            "adjust" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Adjust", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Adjust {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "read_db" => {
                const __FIELDS: &[&str] = &["dim", "binary", "version", "db"];
                let mut dim = None;
                let mut binary = None;
                let mut version = None;
                let mut db = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ReadDb", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "binary" => ::serde::de::set(&mut binary, "binary", __value)?,
                        "version" => ::serde::de::set(&mut version, "version", __value)?,
                        "db" => ::serde::de::set(&mut db, "db", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ReadDb {
                    dim: ::serde::de::required(dim, "dim")?,
                    binary: ::serde::de::required(binary, "binary")?,
                    version: ::serde::de::required(version, "version")?,
                    db: ::serde::de::required(db, "db")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    this: Option<This>,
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

fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let c = crate::fixtures::text_curve::read(path)?;
    Ok(InlineCrv {
        cpts: c.cpts,
        p: c.p,
        u: c.u,
    })
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn of_curve(c: &Curve) -> InlineCrv {
    InlineCrv {
        cpts: c.cpts().iter().map(|p| [p.x, p.y, p.z, p.w]).collect(),
        p: c.degree(),
        u: c.knots().to_vec(),
    }
}

fn resolve(c: &CrvIn) -> Result<InlineCrv, HarnessError> {
    match c {
        CrvIn::File { smc } => read_smc(smc),
        CrvIn::Inline(c) => Ok(c.clone()),
        CrvIn::Interp { interp } => {
            let pts: Vec<Vec3> = interp.pts.iter().map(|&p| v3(p)).collect();
            let c = BSplineCurve::interpolate_points(
                &pts,
                None,
                interp.deg,
                None,
                None,
                false,
                ParamMethod::ChordLength,
            )
            .map_err(|e| harness(format!("interp input: {e}")))?;
            let cur = c.gw_nurb().ok_or_else(|| harness("interp input: no NURB"))?;
            Ok(of_curve(cur))
        }
        CrvIn::Circle { circle } => {
            let f = Axis2Placement::new(
                v3(circle.center),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            );
            let c = BSplineCurve::create_circle_segment(
                3,
                &f,
                circle.radius,
                circle.a0,
                circle.a1,
                NurbCircleParam::Quadratic,
            )
            .map_err(|e| harness(format!("circle input: {e}")))?;
            let cur = c.gw_nurb().ok_or_else(|| harness("circle input: no NURB"))?;
            Ok(of_curve(cur))
        }
    }
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

/// The database bytes of a `ReadDb` input.
fn db_bytes(binary: bool, version: u64, db: &DbIn) -> Result<Vec<u8>, HarnessError> {
    match db {
        DbIn::File { file } => std::fs::read(file).map_err(|e| harness(format!("{file}: {e}"))),
        DbIn::Data(d) => {
            let per = 2 + usize::from(d.dim != 2) + usize::from(d.rat != 0);
            let n_pts = usize::try_from(d.n).map_or(0, |n| n + 1);
            if binary {
                let mut b = Vec::new();
                b.extend_from_slice(&d.n.to_ne_bytes());
                b.extend_from_slice(&d.p.to_ne_bytes());
                b.extend_from_slice(&d.rat.to_ne_bytes());
                b.extend_from_slice(&d.dim.to_ne_bytes());
                if version > 32 {
                    b.extend_from_slice(&d.kt.to_ne_bytes());
                    b.extend_from_slice(&d.form.to_ne_bytes());
                }
                for x in &d.vals {
                    b.extend_from_slice(&x.to_ne_bytes());
                }
                Ok(b)
            } else {
                let mut t = format!("{}\n{}\n{}\n{}\n", d.n, d.p, d.rat, d.dim);
                if version > 32 {
                    let _ = write!(t, "{}\n{}\n", d.kt, d.form);
                }
                let (pts, knots) = d.vals.split_at((n_pts * per).min(d.vals.len()));
                for c in pts.chunks(per) {
                    let s: Vec<String> = c.iter().map(|x| format!("{x:.17e}")).collect();
                    t.push_str(&s.join(" "));
                    t.push('\n');
                }
                for x in knots {
                    let _ = writeln!(t, "{x:.17e}");
                }
                Ok(t.into_bytes())
            }
        }
    }
}

// ---- records ----------------------------------------------------------------------

struct Split<'a> {
    flat: &'a [f64],
    at: usize,
    out: Output,
}

impl Split<'_> {
    fn take(&mut self, k: usize) -> Result<Vec<f64>, HarnessError> {
        let part = self
            .at
            .checked_add(k)
            .and_then(|end| self.flat.get(self.at..end))
            .ok_or_else(|| harness(format!("record too short ({} values)", self.flat.len())))?;
        self.at += k;
        Ok(part.to_vec())
    }

    fn count(&mut self, key: &str) -> Result<usize, HarnessError> {
        let x = self.take(1)?.first().copied().unwrap_or(f64::NAN);
        if x.fract() != 0.0 || !(0.0..=1e7).contains(&x) {
            return Err(harness(format!("bad count {x} in record")));
        }
        let out = std::mem::take(&mut self.out);
        self.out = out.int(key, x as i64);
        Ok(x as usize)
    }

    fn vals(&mut self, key: &str, k: usize) -> Result<(), HarnessError> {
        let v = self.take(k)?;
        let out = std::mem::take(&mut self.out);
        self.out = out.values(key, v);
        Ok(())
    }

    fn state(&mut self, pfx: &str) -> Result<(), HarnessError> {
        let flags = self.take(6)?;
        let has = flags.get(5).copied() == Some(1.0);
        let out = std::mem::take(&mut self.out);
        self.out = out.values(&format!("{pfx}flags"), flags);
        if has {
            let dims = self.take(3)?;
            let cnt = |i: usize| dims.get(i).copied().unwrap_or(f64::NAN);
            let (n, m) = (cnt(0), cnt(2));
            if n.fract() != 0.0
                || m.fract() != 0.0
                || !(0.0..=1e6).contains(&n)
                || !(0.0..=1e6).contains(&m)
            {
                return Err(harness(format!("bad curve dims {dims:?}")));
            }
            let out = std::mem::take(&mut self.out);
            self.out = out.values(&format!("{pfx}dims"), dims);
            self.vals(&format!("{pfx}cpts"), 4 * (n as usize + 1))?;
            self.vals(&format!("{pfx}u"), m as usize + 1)?;
        }
        Ok(())
    }

    /// A flag, then the state of a new curve when it is set.
    fn new_curve(&mut self) -> Result<(), HarnessError> {
        let has = self.take(1)?;
        let created = has.first().copied() == Some(1.0);
        let out = std::mem::take(&mut self.out);
        self.out = out.values("new", has);
        if created {
            self.state("new_")?;
        }
        Ok(())
    }
}

/// Splits a flat record into keys (layout in the module docs).
fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut s = Split {
        flat,
        at: 0,
        out: Output::new(),
    };
    let status = s.take(1)?;
    let ok = status.first().copied() == Some(0.0);
    s.out = s.out.values("status", status);
    if ok {
        match &i.op {
            OpIn::Intersector
            | OpIn::Repeated { .. }
            | OpIn::C0
            | OpIn::Degenerate { .. }
            | OpIn::Analytic { .. } => s.vals("flag", 1)?,
            OpIn::Unique => s.vals("unique", 1)?,
            OpIn::MaxDomain | OpIn::Reverse { .. } => s.vals("ivl", 2)?,
            OpIn::IsLine { .. } => {
                let f = s.take(1)?;
                let yes = f.first().copied() == Some(1.0);
                s.out = s.out.values("flag", f);
                if yes {
                    s.vals("line", 6)?;
                }
            }
            OpIn::BBox {
                normal,
                pseudo,
                polar,
                ..
            } => {
                if *normal {
                    s.vals("normal", 6)?;
                }
                if *pseudo {
                    s.vals("pseudo", 15)?;
                }
                if *polar {
                    s.vals("polar", 14)?;
                }
            }
            OpIn::Join { .. } | OpIn::Point { .. } | OpIn::ReadDb { .. } => s.new_curve()?,
            OpIn::Offset { .. } => {
                s.vals("gap", 1)?;
                s.new_curve()?;
            }
            OpIn::Canonical => {
                s.vals("canon_head", 4)?;
                let np = s.count("canon_np")?;
                s.vals("canon_pts", 3 * np)?;
                let nk = s.count("canon_nk")?;
                s.vals("canon_knots", nk)?;
                s.vals("canon_mults", nk)?;
                let nw = s.count("canon_nw")?;
                s.vals("canon_w", nw)?;
            }
            OpIn::Expert { .. } => {
                let k = s.count("expert_len")?;
                s.vals("expert", k)?;
            }
            OpIn::Polygon { .. } => {
                let k = s.count("polygon_count")?;
                s.vals("polygon", 3 * k)?;
            }
            OpIn::Match { .. }
            | OpIn::Elevate { .. }
            | OpIn::SetCanonical { .. }
            | OpIn::SetCp { .. }
            | OpIn::Adjust { .. } => {}
        }
    }
    if let OpIn::Join { segs, .. } = &i.op {
        for k in 0..segs.len() {
            s.state(&format!("s{k}_"))?;
        }
    }
    if i.this.is_some() {
        s.state("this_")?;
    }
    if s.at != flat.len() {
        return Err(harness(format!(
            "record has {} trailing values",
            flat.len() - s.at
        )));
    }
    Ok(s.out)
}

// ---- Rust side --------------------------------------------------------------------

fn to_curve(c: &InlineCrv) -> Result<Curve, HarnessError> {
    let n = c.cpts.len().checked_sub(1).ok_or_else(|| harness("empty curve"))?;
    let m = c.u.len().checked_sub(1).ok_or_else(|| harness("empty knots"))?;
    let mut cur = allocate_nurb_curve(n, c.p, m).map_err(|e| harness(format!("curve: {e}")))?;
    for (d, s) in cur.cpts_mut().iter_mut().zip(&c.cpts) {
        d.x = s[0];
        d.y = s[1];
        d.z = s[2];
        d.w = s[3];
    }
    cur.knots_mut().copy_from_slice(&c.u);
    Ok(cur)
}

fn build_this(t: &This) -> Result<BSplineCurve, HarnessError> {
    let mut c = match &t.crv {
        Some(crv) => BSplineCurve::from_nurb(to_curve(&resolve(crv)?)?, t.dim, false),
        None => BSplineCurve::new(t.dim),
    };
    c.set_out_of_bounds_enabled(t.oob);
    Ok(c)
}

fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn dump_state(o: &mut Vec<f64>, c: &BSplineCurve) {
    o.extend([
        c.dim() as f64,
        flag(c.is_out_of_bounds_enabled()),
        flag(c.is_nurb_borrowed()),
        f64::from(c.knot_type() as i32),
        f64::from(c.form() as i32),
        flag(c.gw_nurb().is_some()),
    ]);
    if let Some(cur) = c.gw_nurb() {
        o.extend([cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
        for p in cur.cpts() {
            o.extend([p.x, p.y, p.z, p.w]);
        }
        o.extend_from_slice(cur.knots());
    }
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

fn form_of(v: u8) -> Result<BSplineCurveForm, HarnessError> {
    Ok(match v {
        0 => BSplineCurveForm::PolylineForm,
        1 => BSplineCurveForm::CircularArc,
        2 => BSplineCurveForm::EllipticArc,
        3 => BSplineCurveForm::ParabolicArc,
        4 => BSplineCurveForm::HyperbolicArc,
        5 => BSplineCurveForm::HelicalArc,
        6 => BSplineCurveForm::Unspecified,
        _ => return Err(harness(format!("bad form {v}"))),
    })
}

fn knot_type_of(v: u8) -> Result<KnotType, HarnessError> {
    Ok(match v {
        0 => KnotType::UniformKnots,
        1 => KnotType::Unspecified,
        2 => KnotType::QuasiUniformKnots,
        3 => KnotType::PiecewiseBezierKnots,
        4 => KnotType::Unknown,
        _ => return Err(harness(format!("bad knot type {v}"))),
    })
}

fn cp_form_of(v: u8) -> Result<ControlPointForm, HarnessError> {
    ControlPointForm::from_code(i64::from(v)).ok_or_else(|| harness(format!("bad form {v}")))
}

/// The outcome of a Rust op: success (outputs pushed), an upstream status, or a
/// harness problem.
enum Fail {
    Solid(SolidError),
    Harness(HarnessError),
}

impl From<SolidError> for Fail {
    fn from(e: SolidError) -> Self {
        Fail::Solid(e)
    }
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

fn push_new(o: &mut Vec<f64>, c: Option<&BSplineCurve>) {
    o.push(flag(c.is_some()));
    if let Some(c) = c {
        dump_state(o, c);
    }
}

fn push_flag(o: &mut Vec<f64>, b: bool) {
    o.push(flag(b));
}

/// Runs a static op other than `Join`; pushes its outputs (after the status).
fn rust_static(op: &OpIn, o: &mut Vec<f64>) -> Result<(), Fail> {
    match op {
        OpIn::Point { p } => {
            let c = BSplineCurve::create_point_curve(v3(*p))?;
            push_new(o, Some(&c));
        }
        OpIn::ReadDb {
            dim,
            binary,
            version,
            db,
        } => {
            let bytes = db_bytes(*binary, *version, db)?;
            let mut r = DatabaseReader::new();
            r.open_for_read(bytes, if *binary { FileType::Binary } else { FileType::Ascii });
            let c = BSplineCurve::read_from_db(&mut r, *dim, *version)?;
            push_new(o, Some(&c));
        }
        _ => return Err(harness("not a static op").into()),
    }
    Ok(())
}

/// Runs a curve op on `c`; pushes its outputs (after the status) on success.
fn rust_curve(k: &Kernel, op: &OpIn, c: &mut BSplineCurve, o: &mut Vec<f64>) -> Result<(), Fail> {
    let ivl = |a: f64, b: f64| Extent1d::from_min_max(a, b);
    match op {
        OpIn::Intersector => push_flag(o, c.is_intersector_approx()?),
        OpIn::BBox {
            a,
            b,
            normal,
            pseudo,
            polar,
        } => {
            let req = BoundingBoxRequest {
                normal: *normal,
                pseudo: *pseudo,
                polar: *polar,
            };
            let bx = c.calculate_bounding_box(&ivl(*a, *b), req)?;
            if let Some(nb) = bx.normal {
                o.extend((0..3).map(|i| nb.min_at(i)));
                o.extend((0..3).map(|i| nb.max_at(i)));
            }
            if let Some(pb) = bx.pseudo {
                for v in pb.basis() {
                    push3(o, *v);
                }
                for iv in pb.intervals() {
                    o.extend([iv.min(), iv.max()]);
                }
            }
            if let Some(pl) = bx.polar {
                o.push(f64::from(pl.state().code()));
                for v in pl.basis() {
                    push3(o, *v);
                }
                let d = pl.domain();
                o.extend([d.u_min(), d.v_min(), d.u_max(), d.v_max()]);
            }
        }
        OpIn::Analytic { a, b } => push_flag(o, c.create_analytic_curve(&Kernel::default(), &ivl(*a, *b))?.is_some()),
        OpIn::Offset { tol, n, d, matched } => {
            let (r, gap) = c.create_simple_offset(&Kernel::default(), *tol, v3(*n), *d, *matched)?;
            o.push(gap);
            push_new(o, Some(&r));
        }
        OpIn::Repeated { tol } => push_flag(o, c.has_repeated_end_control_points(k, *tol)?),
        OpIn::Canonical => {
            let k = c.canonical()?;
            o.extend([
                k.dim as f64,
                k.degree as f64,
                f64::from(k.form as i32),
                f64::from(k.knot_type as i32),
            ]);
            o.push(k.control_points.len() as f64);
            for p in &k.control_points {
                push3(o, *p);
            }
            o.push(k.knots.len() as f64);
            o.extend_from_slice(&k.knots);
            o.extend(k.knot_multiplicities.iter().map(|&m| m as f64));
            o.push(k.weights.len() as f64);
            o.extend_from_slice(&k.weights);
        }
        OpIn::IsLine { ns, tol } => match c.is_line(*ns as u64, *tol)? {
            Some((p, v)) => {
                o.push(1.0);
                push3(o, p);
                push3(o, v);
            }
            None => o.push(0.0),
        },
        OpIn::C0 => push_flag(o, c.is_piecewise_c0()?),
        OpIn::Degenerate { tol, ivl: iv } => {
            let e = iv.map(|[a, b]| ivl(a, b));
            push_flag(o, c.is_degenerate(k, *tol, e.as_ref())?);
        }
        OpIn::Expert {
            form,
            start,
            end,
            stride,
        } => {
            let v = c.control_points_expert(cp_form_of(*form)?, *start, *end, *stride)?;
            o.push(v.len() as f64);
            o.extend_from_slice(&v);
        }
        OpIn::MaxDomain => {
            let d = c.max_analytic_domain(k)?;
            o.extend([d.min(), d.max()]);
        }
        OpIn::Unique => o.push(c.number_of_unique_knots()? as f64),
        OpIn::Polygon { a, b } => {
            let pts = c.polygon(&ivl(*a, *b))?;
            o.push(pts.len() as f64);
            for p in pts {
                push3(o, p);
            }
        }
        OpIn::Match { other } => {
            let other = build_this(other)?;
            c.match_weights(&other)?;
        }
        OpIn::Elevate { deg } => c.degree_elevate(*deg)?,
        OpIn::Reverse { a, b } => {
            let r = c.reverse_parameterization(&ivl(*a, *b))?;
            o.extend([r.min(), r.max()]);
        }
        OpIn::SetCanonical { data } => {
            let pts: Vec<Vec3> = data.pts.iter().map(|&p| v3(p)).collect();
            c.set_canonical(&CanonicalData {
                dim: data.dim,
                degree: data.deg,
                control_points: &pts,
                form: form_of(data.form)?,
                knot_multiplicities: &data.mults,
                knots: &data.knots,
                knot_type: knot_type_of(data.kt)?,
                weights: data.weights.as_deref(),
                trim: data.trim.map(|[a, b]| ivl(a, b)),
            })?;
        }
        OpIn::SetCp { form, index, p, w } => {
            c.set_control_point(cp_form_of(*form)?, *index, v3(*p), *w)?;
        }
        OpIn::Adjust { a, b } => {
            let k = Kernel::default();
            c.adjust_step_interval(&k, &ivl(*a, *b))?;
        }
        _ => return Err(harness("not a curve op").into()),
    }
    Ok(())
}

fn rust(k: &Kernel, i: &Inputs) -> Result<Output, HarnessError> {
    // joins: status, new curve, then every segment
    if let OpIn::Join { segs, senses } = &i.op {
        let mut set = segs.iter().map(build_this).collect::<Result<Vec<_>, _>>()?;
        let mut o = Vec::new();
        match BSplineCurve::create_by_joining(&mut set, senses.as_deref()) {
            Ok(c) => {
                o.push(0.0);
                push_new(&mut o, Some(&c));
            }
            Err(e) => {
                if let Some(d) = Output::unported(&e) {
                    return Ok(d);
                }
                o.push(status(&e));
            }
        }
        for c in &set {
            dump_state(&mut o, c);
        }
        return to_output(i, &o);
    }

    let mut this = i.this.as_ref().map(build_this).transpose()?;
    let mut o = vec![0.0];
    let res = match this.as_mut() {
        Some(c) => rust_curve(k, &i.op, c, &mut o),
        None => rust_static(&i.op, &mut o),
    };
    match res {
        Ok(()) => {}
        Err(Fail::Harness(e)) => return Err(e),
        Err(Fail::Solid(e)) => {
            if let Some(d) = Output::unported(&e) {
                return Ok(d);
            }
            o = vec![status(&e)];
        }
    }
    if let Some(c) = &this {
        dump_state(&mut o, c);
    }
    to_output(i, &o)
}

// ---- generated cases --------------------------------------------------------------

/// A random clamped curve: degree `p`, `extra` interior knots (fewer when they
/// collide) with multiplicities up to `max_mult`, 2D or 3D, rational or not.
fn gen_crv_full(
    rng: &mut Rng,
    p: usize,
    extra: usize,
    max_mult: usize,
    rational: bool,
    three_d: bool,
) -> InlineCrv {
    let (a, len) = if rng.chance(0.3) {
        (rng.below(5) as f64 - 2.0, 1.0 + rng.below(6) as f64)
    } else {
        (rng.uniform(-5.0, 5.0), rng.uniform(0.25, 10.0))
    };
    let b = a + len;
    let mut inner: Vec<f64> = Vec::new();
    let mut used: Vec<f64> = Vec::new();
    let mut remaining = extra;
    let mut attempts = 0;
    while remaining > 0 && attempts < 64 {
        attempts += 1;
        let v = if rng.chance(0.3) {
            a + len * (1.0 + rng.below(15) as f64) / 16.0
        } else {
            rng.uniform(a, b)
        };
        if v <= a || v >= b || used.iter().any(|&u| (u - v).abs() < 1e-6 * len) {
            continue;
        }
        used.push(v);
        let mult = if max_mult > 1 && rng.chance(0.25) {
            1 + rng.below(max_mult.min(remaining) as u64) as usize
        } else {
            1
        };
        inner.extend(std::iter::repeat_n(v, mult));
        remaining = remaining.saturating_sub(mult);
    }
    inner.sort_by(f64::total_cmp);
    let n = p + inner.len();
    let mut u = vec![a; p + 1];
    u.extend(inner);
    u.extend(std::iter::repeat_n(b, p + 1));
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

fn gen_crv(rng: &mut Rng) -> InlineCrv {
    let p = 1 + rng.below(6) as usize;
    let extra = rng.below(8) as usize;
    let rational = rng.chance(0.25);
    let three_d = rng.chance(0.75);
    gen_crv_full(rng, p, extra, p, rational, three_d)
}

/// A piecewise C0 cubic (every interior knot triple), as intersection curves are.
fn gen_pw_c0(rng: &mut Rng) -> InlineCrv {
    let segs = 1 + rng.below(4) as usize;
    let a = rng.uniform(-2.0, 2.0);
    let mut u = vec![a; 4];
    let mut t = a;
    for s in 0..segs {
        t += rng.uniform(0.2, 2.0);
        let mult = if s + 1 == segs { 4 } else { 3 };
        u.extend(std::iter::repeat_n(t, mult));
    }
    let n = u.len() - 5;
    let mut cpts = Vec::with_capacity(n + 1);
    let mut p = rng.point3(-5.0, 5.0);
    for _ in 0..=n {
        let d = rng.point3(-2.0, 2.0);
        p = [p[0] + d[0] + 1.0, p[1] + d[1], p[2] + d[2]];
        cpts.push([p[0], p[1], p[2], NOW]);
    }
    InlineCrv { cpts, p: 3, u }
}

/// A non-rational Bezier line with evenly spaced (or slightly perturbed) points.
fn gen_line_bezier(rng: &mut Rng) -> InlineCrv {
    let p = 1 + rng.below(4) as usize;
    let s = rng.point3(-5.0, 5.0);
    let e = rng.point3(-5.0, 5.0);
    let jitter = if rng.chance(0.3) { 1e-3 } else { 0.0 };
    let cpts = (0..=p)
        .map(|i| {
            let t = i as f64 / p as f64;
            let j = if i > 0 && i < p { jitter } else { 0.0 };
            [
                s[0] + t * (e[0] - s[0]) + j,
                s[1] + t * (e[1] - s[1]),
                s[2] + t * (e[2] - s[2]),
                NOW,
            ]
        })
        .collect();
    let (a, b) = (rng.uniform(-2.0, 2.0), rng.uniform(2.5, 6.0));
    let mut u = vec![a; p + 1];
    u.extend(std::iter::repeat_n(b, p + 1));
    InlineCrv { cpts, p, u }
}

fn ends(c: &InlineCrv) -> (f64, f64) {
    (
        c.u.first().copied().unwrap_or(0.0),
        c.u.last().copied().unwrap_or(1.0),
    )
}

fn this_of(rng: &mut Rng, c: InlineCrv) -> This {
    let three_d = c.cpts.first().is_some_and(|p| p[2] != NOZ);
    This {
        dim: if three_d { 3 } else { 2 },
        oob: rng.chance(0.2),
        crv: Some(CrvIn::Inline(c)),
    }
}

/// The Euclidean end point of an inline curve.
fn last_point(c: &InlineCrv) -> [f64; 3] {
    let [x, y, z, w] = c.cpts.last().copied().unwrap_or([0.0, 0.0, 0.0, NOW]);
    let z = if z == NOZ { 0.0 } else { z };
    if w == NOW {
        [x, y, z]
    } else {
        [x / w, y / w, z / w]
    }
}

fn first_point(c: &InlineCrv) -> [f64; 3] {
    let [x, y, z, w] = c.cpts.first().copied().unwrap_or([0.0, 0.0, 0.0, NOW]);
    let z = if z == NOZ { 0.0 } else { z };
    if w == NOW {
        [x, y, z]
    } else {
        [x / w, y / w, z / w]
    }
}

/// Moves `c` so that its start (or end, when `at_end`) is `to`.
fn translate_to(c: &mut InlineCrv, at: [f64; 3], to: [f64; 3]) {
    let d = [to[0] - at[0], to[1] - at[1], to[2] - at[2]];
    for p in &mut c.cpts {
        let w = if p[3] == NOW { 1.0 } else { p[3] };
        p[0] += d[0] * w;
        p[1] += d[1] * w;
        if p[2] != NOZ {
            p[2] += d[2] * w;
        }
    }
}

/// End-to-end connected segments (some reversed through their senses).
fn gen_join(rng: &mut Rng) -> OpIn {
    let k = 1 + rng.below(4) as usize;
    let three_d = rng.chance(0.7);
    let any_rational = rng.chance(0.3);
    let mut segs: Vec<InlineCrv> = Vec::with_capacity(k);
    let mut senses = Vec::with_capacity(k);
    let mut cur_end: Option<[f64; 3]> = None;
    for _ in 0..k {
        let p = 1 + rng.below(4) as usize;
        let extra = rng.below(3) as usize;
        let rational = any_rational && rng.chance(0.5);
        let mut c = gen_crv_full(rng, p, extra, 1, rational, three_d);
        let sense = rng.chance(0.7);
        if let Some(e) = cur_end {
            // the joined start of this segment is its start (sense) or its end
            let at = if sense { first_point(&c) } else { last_point(&c) };
            translate_to(&mut c, at, e);
        }
        cur_end = Some(if sense { last_point(&c) } else { first_point(&c) });
        senses.push(sense);
        segs.push(c);
    }
    let with_senses = rng.chance(0.6) || senses.iter().any(|s| !s);
    if three_d && rng.chance(0.2) {
        // mixed dimensions: some segments 2D (the 3D ones are made 2D by the join)
        for c in &mut segs {
            if rng.chance(0.5) {
                for q in &mut c.cpts {
                    q[2] = NOZ;
                }
            }
        }
    }
    let mut segs: Vec<This> = segs.into_iter().map(|c| this_of(rng, c)).collect();
    if rng.chance(0.1) {
        // a gap: the join fails
        if let Some(This {
            crv: Some(CrvIn::Inline(c)),
            ..
        }) = segs.last_mut()
        {
            if let Some(p) = c.cpts.first_mut() {
                p[0] += 1.0;
            }
        }
    }
    OpIn::Join {
        segs,
        senses: if with_senses { Some(senses) } else { None },
    }
}

fn gen_canon(rng: &mut Rng) -> CanonIn {
    let deg = 1 + rng.below(4) as usize;
    let extra = rng.below(4) as usize;
    let ncp = deg + 1 + extra;
    let pts = (0..ncp).map(|_| rng.point3(-5.0, 5.0)).collect();
    let mut knots = vec![0.0];
    let mut mults = vec![deg + 1];
    for i in 0..extra {
        knots.push((i + 1) as f64);
        mults.push(1);
    }
    knots.push((extra + 1) as f64);
    mults.push(deg + 1);
    CanonIn {
        dim: *rng.choose(&[3u64, 3, 2]).unwrap_or(&3),
        deg,
        pts,
        form: rng.below(7) as u8,
        knots,
        mults,
        kt: rng.below(5) as u8,
        weights: if rng.chance(0.3) {
            Some((0..ncp).map(|_| rng.uniform(0.5, 2.0)).collect())
        } else {
            None
        },
        trim: None,
    }
}

fn gen_curve_op(rng: &mut Rng) -> Inputs {
    let pick = rng.below(20);
    let c = match pick {
        0 if rng.chance(0.6) => gen_pw_c0(rng),
        1 | 7 if rng.chance(0.5) => gen_line_bezier(rng),
        _ => gen_crv(rng),
    };
    let (a, b) = ends(&c);
    let len = b - a;
    let n = c.cpts.len() - 1;
    let p = c.p;
    let sub = |rng: &mut Rng| {
        let x = rng.uniform(a, b);
        let y = rng.uniform(a, b);
        match rng.below(5) {
            0 => (a, b),
            1 => (a, x.max(y)),
            2 => (x.min(y), b),
            _ => (x.min(y), x.max(y)),
        }
    };
    let op = match pick {
        0 => OpIn::Intersector,
        1 => {
            let (x, y) = sub(rng);
            OpIn::BBox {
                a: x,
                b: y,
                normal: rng.chance(0.8),
                pseudo: rng.chance(0.7),
                polar: rng.chance(0.6),
            }
        }
        2 => {
            let (x, y) = sub(rng);
            OpIn::Analytic { a: x, b: y }
        }
        3 => OpIn::Canonical,
        4 => OpIn::C0,
        5 => OpIn::Unique,
        6 => {
            let (x, y) = sub(rng);
            OpIn::Polygon {
                a: x,
                b: if rng.chance(0.1) { y + len } else { y },
            }
        }
        7 => OpIn::IsLine {
            ns: rng.below(12) as usize,
            tol: *rng.choose(&[1e-9, 1e-6, 1e-3, 0.1, 0.0]).unwrap_or(&1e-6),
        },
        8 => {
            let start = rng.below(n as u64 + 2) as usize;
            let end = start + rng.below(4) as usize;
            OpIn::Expert {
                form: rng.below(3) as u8,
                start,
                end,
                stride: 2 + rng.below(5) as usize,
            }
        }
        9 => {
            let other = if rng.chance(0.8) {
                // the same geometry, other weights
                let mut o = c.clone();
                let make_rational = rng.chance(0.6);
                for q in &mut o.cpts {
                    if q[3] == NOW && !make_rational {
                        continue;
                    }
                    let f = if rng.chance(0.3) { 1.0 } else { rng.uniform(0.4, 2.5) };
                    if q[3] == NOW {
                        q[3] = 1.0;
                    }
                    q[0] *= f;
                    q[1] *= f;
                    if q[2] != NOZ {
                        q[2] *= f;
                    }
                    q[3] *= f;
                }
                o
            } else {
                gen_crv(rng)
            };
            OpIn::Match {
                other: this_of(rng, other),
            }
        }
        10 => OpIn::Elevate {
            deg: if rng.chance(0.1) {
                p.saturating_sub(1)
            } else {
                p + rng.below(4) as usize
            },
        },
        11 | 12 => {
            let (x, y) = sub(rng);
            OpIn::Reverse { a: x, b: y }
        }
        13 => OpIn::SetCanonical {
            data: gen_canon(rng),
        },
        14 | 15 => OpIn::SetCp {
            form: rng.below(3) as u8,
            index: rng.below(n as u64 + 2) as usize,
            p: rng.point3(-5.0, 5.0),
            w: *rng.choose(&[1.0, 2.0, 0.5, 1.5]).unwrap_or(&1.0),
        },
        16 => {
            let (x, y) = match rng.below(4) {
                0 => (a - rng.uniform(0.05, 0.5) * len, b),
                1 => (a, b + rng.uniform(0.05, 0.5) * len),
                2 => (a - rng.uniform(0.05, 0.5) * len, b + rng.uniform(0.05, 0.5) * len),
                _ => sub(rng),
            };
            OpIn::Adjust { a: x, b: y }
        }
        17 => OpIn::Repeated {
            tol: *rng.choose(&[0.0, 1e-5, 0.1]).unwrap_or(&0.0),
        },
        18 => OpIn::Degenerate {
            tol: 1e-9,
            ivl: if rng.chance(0.5) { Some([a, b]) } else { None },
        },
        _ => OpIn::MaxDomain,
    };
    Inputs {
        this: Some(this_of(rng, c)),
        op,
    }
}

fn gen_static_op(rng: &mut Rng) -> Inputs {
    let op = match rng.below(6) {
        0..=2 => gen_join(rng),
        3 => OpIn::Point {
            p: rng.point3(-10.0, 10.0),
        },
        _ => {
            let c = gen_crv(rng);
            let rat = c.cpts.first().is_some_and(|p| p[3] != NOW);
            let three = c.cpts.first().is_some_and(|p| p[2] != NOZ);
            let mut vals = Vec::new();
            for q in &c.cpts {
                vals.extend([q[0], q[1]]);
                if three {
                    vals.push(q[2]);
                }
                if rat {
                    vals.push(q[3]);
                }
            }
            vals.extend_from_slice(&c.u);
            let version = *rng.choose(&[30u64, 33, 40]).unwrap_or(&30);
            OpIn::ReadDb {
                dim: *rng.choose(&[3u64, 2]).unwrap_or(&3),
                binary: rng.chance(0.5),
                version,
                db: DbIn::Data(DbData {
                    n: (c.cpts.len() - 1) as i64,
                    p: c.p as i16,
                    rat: i16::from(rat),
                    dim: if three { 3 } else { 2 },
                    kt: rng.below(5),
                    form: rng.below(7),
                    vals,
                }),
            }
        }
    };
    Inputs { this: None, op }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    if rng.chance(0.25) {
        gen_static_op(rng)
    } else {
        gen_curve_op(rng)
    }
}

// ---- input contract ---------------------------------------------------------------
//
// The generator keeps a case only when it is inside the routines' input contract (ported
// from the upstream harness's validator): well-formed clamped curves (`m = n+p+1`,
// `1 <= p <= n`, `p <= MAX_DEGREE`, finite data, consistent dimension and rationality,
// positive weights, bounded Euclidean points, non-decreasing knots with end
// multiplicity exactly `p+1` and interior multiplicity at most `p`; for `Reverse` also
// unclamped knots with a non-empty defined interval `[U[p], U[m-p]]` and no
// multiplicity above `p+1`), dimensions 1 to 8, a curve without NURB only for the op
// that handles one (`Repeated`), counts and codes in range, and per op the
// restrictions documented on [`op_ok`]. Hostile inputs are fixtures; the generated
// cases exercise the working path.

/// Largest control point index of a generated curve.
const MAX_INDEX: usize = 2048;
/// Largest NURB degree.
const MAX_DEGREE: usize = 17;
/// Largest magnitude of coordinates and parameters.
const MAX_COORD: f64 = 1e6;
/// Largest number of segments of `Join`.
const MAX_SEGMENTS: usize = 16;
/// Largest degree of a `Join` segment.
const MAX_JOIN_DEGREE: usize = 9;
/// Largest extension (or out-of-range parameter), relative to the curve's range.
const MAX_REL_DIST: f64 = 16.0;
/// Largest number of samples of `IsLine`.
const MAX_SAMPLES: usize = 200;
/// Largest stride of `Expert`.
const MAX_STRIDE: usize = 16;
/// Largest new degree of `Elevate`.
const MAX_NEW_DEGREE: usize = 24;
/// Largest control point / knot count of `ReadDb`.
const MAX_DB_INDEX: usize = 2048;
/// Largest dimension code of a curve block.
const MAX_DIM: u64 = 8;
/// Largest `ReadDb` stream, in bytes.
const MAX_DB_BYTES: usize = 1 << 20;

/// Finite and at most [`MAX_COORD`] in magnitude.
fn fin(v: f64) -> bool {
    v.is_finite() && v.abs() <= MAX_COORD
}

fn fin3(v: &[f64; 3]) -> bool {
    v.iter().all(|&c| fin(c))
}

/// The Euclidean point of a stored control point (`NOZ` -> `z = 0`, `NOW` ->
/// non-rational).
fn euclid([x, y, z, w]: [f64; 4]) -> [f64; 3] {
    let z = if z == NOZ { 0.0 } else { z };
    if w == NOW {
        [x, y, z]
    } else {
        [x / w, y / w, z / w]
    }
}

/// A curve block inside the contract.
#[derive(Debug, Clone)]
struct CurveInfo {
    dim: u64,
    /// Euclidean control points (empty without NURB).
    pts: Vec<[f64; 3]>,
    p: usize,
    knots: Vec<f64>,
    three_d: bool,
    has_nurb: bool,
}

impl CurveInfo {
    fn range(&self) -> (f64, f64) {
        (
            self.knots.first().copied().unwrap_or(0.0),
            self.knots.last().copied().unwrap_or(0.0),
        )
    }
}

/// The curve `c` of a block of dimension `dim` when it is inside the contract. With
/// `unclamped_ok` (`Reverse`: `ReverseParameterization` reverses any knot vector) the
/// end knots need not be clamped: the defined interval `[U[p], U[m-p]]` must be
/// non-empty and no knot repeat more than `p + 1` times.
fn curve_info(c: &InlineCrv, dim: u64, unclamped_ok: bool) -> Option<CurveInfo> {
    let n = c.cpts.len().saturating_sub(1);
    let p = c.p;
    let m = c.u.len().saturating_sub(1);
    if n > MAX_INDEX || p > MAX_DEGREE || m > MAX_INDEX + MAX_DEGREE + 1 {
        return None;
    }
    if p == 0 || p > n || m != n + p + 1 {
        return None;
    }
    let [_, _, z0, w0] = *c.cpts.first()?;
    let mut pts = Vec::with_capacity(c.cpts.len());
    for &[x, y, z, w] in &c.cpts {
        if (z == NOZ) != (z0 == NOZ) || (w == NOW) != (w0 == NOW) {
            return None;
        }
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !w.is_finite() {
            return None;
        }
        if w != NOW && w <= 0.0 {
            return None;
        }
        let e = euclid([x, y, z, w]);
        if !e.iter().all(|&v| fin(v)) {
            return None;
        }
        pts.push(e);
    }
    let knots = &c.u;
    if !knots.iter().all(|&k| fin(k)) || knots.windows(2).any(|w| w.first() > w.last()) {
        return None;
    }
    let (&a, &b) = (knots.first()?, knots.last()?);
    let head = knots.get(..=p)?;
    let tail = knots.get(m - p..)?;
    let inner = knots.get(p + 1..m - p)?;
    let info = CurveInfo {
        dim,
        pts,
        p,
        knots: knots.clone(),
        three_d: z0 != NOZ,
        has_nurb: true,
    };
    if unclamped_ok {
        let (&lo, &hi) = (knots.get(p)?, knots.get(m - p)?);
        if lo >= hi || hi - lo < 1e-6 * lo.abs().max(hi.abs()) {
            return None;
        }
        let mut run = 1;
        for w in knots.windows(2) {
            run = if w.first() == w.last() { run + 1 } else { 1 };
            if run > p + 1 {
                return None;
            }
        }
        return Some(info);
    }
    if a >= b || head.iter().any(|&k| k != a) || tail.iter().any(|&k| k != b) {
        return None;
    }
    if b - a < 1e-6 * a.abs().max(b.abs()) {
        return None;
    }
    if inner.iter().any(|&k| k == a || k == b) {
        return None;
    }
    let mut run = 1;
    for w in inner.windows(2) {
        run = if w.first() == w.last() { run + 1 } else { 1 };
        if run > p {
            return None;
        }
    }
    Some(info)
}

/// A curve block (`dim` 1 to 8, `oob`, an optional curve) inside the contract.
fn block_info(t: &This, unclamped_ok: bool) -> Option<CurveInfo> {
    if t.dim == 0 || t.dim > MAX_DIM {
        return None;
    }
    match &t.crv {
        Some(c) => curve_info(&resolve(c).ok()?, t.dim, unclamped_ok),
        None => Some(CurveInfo {
            dim: t.dim,
            pts: Vec::new(),
            p: 0,
            knots: Vec::new(),
            three_d: false,
            has_nurb: false,
        }),
    }
}

/// An interval `a b`, finite and within [`MAX_REL_DIST`] ranges of the curve's; returns
/// it ordered.
fn interval_ok(x: f64, y: f64, c: &CurveInfo) -> Option<(f64, f64)> {
    if !fin(x) || !fin(y) {
        return None;
    }
    let (lo, hi) = (x.min(y), x.max(y));
    let (a, b) = c.range();
    let far = MAX_REL_DIST * (b - a);
    (lo >= a - far && hi <= b + far).then_some((lo, hi))
}

/// `SetCanonical` data (as `CreateCanonical` of `nurbs.b_spline_curve_p1`): counts and
/// codes in range, finite values, one multiplicity per knot, and, where the routine's
/// own checks pass, at least one control point and `ncp + deg + 1` knots.
fn canonical_ok(c: &CanonIn) -> bool {
    let ncp = c.pts.len();
    let nk = c.knots.len();
    if c.dim > MAX_DIM
        || c.deg > 40
        || ncp > MAX_INDEX
        || !c.pts.iter().all(fin3)
        || c.form > 6
        || nk > MAX_INDEX
        || c.mults.len() != nk
        || !c.knots.iter().all(|&k| fin(k))
        || c.mults.iter().any(|&m| m > 64)
        || c.kt > 4
        || !c.trim.is_none_or(|t| t.iter().all(|&v| fin(v)))
    {
        return false;
    }
    let total: usize = c.mults.iter().sum();
    let weights_ok = match &c.weights {
        Some(w) => {
            if w.len() > MAX_INDEX || !w.iter().all(|&v| fin(v)) {
                return false;
            }
            w.len() == ncp
        }
        None => true,
    };
    let checked = (1..=3).contains(&c.dim) && (1..=32).contains(&c.deg) && weights_ok;
    !(checked && (ncp == 0 || total < ncp + c.deg + 1))
}

/// The numbers of one line of an ASCII stream (at least `min`, all finite).
fn line_numbers(line: &str, min: usize) -> Option<Vec<f64>> {
    let v: Vec<f64> = line
        .split_whitespace()
        .map(|t| t.parse::<f64>().ok())
        .collect::<Option<_>>()?;
    (v.len() >= min && v.iter().all(|x| x.is_finite())).then_some(v)
}

fn int_of(v: f64, max: usize) -> Option<usize> {
    (v.fract() == 0.0 && v >= 0.0 && v <= max as f64).then_some(v as usize)
}

/// A database stream holding every value `ReadFromDB` reads, with sizes in range.
fn db_ok(bytes: &[u8], ascii: bool, version: u64) -> bool {
    if ascii {
        let Ok(text) = core::str::from_utf8(bytes) else {
            return false;
        };
        let mut lines = text.split('\n');
        let mut next = |min: usize| line_numbers(lines.next()?, min);
        let get = |l: &[f64]| l.first().copied().unwrap_or(-1.0);
        let parsed = (|| {
            let n = int_of(get(&next(1)?), MAX_DB_INDEX)?;
            let p = int_of(get(&next(1)?), MAX_DEGREE)?;
            let rat = get(&next(1)?);
            let dim = get(&next(1)?);
            if rat.fract() != 0.0
                || rat.abs() > 32767.0
                || dim.fract() != 0.0
                || !(0.0..=8.0).contains(&dim)
            {
                return None;
            }
            if version > 32 {
                int_of(get(&next(1)?), 4)?;
                int_of(get(&next(1)?), 6)?;
            }
            let per = 2 + usize::from(dim != 2.0) + usize::from(rat != 0.0);
            for _ in 0..=n {
                next(per)?;
            }
            for _ in 0..n + p + 2 {
                next(1)?;
            }
            Some(())
        })();
        parsed.is_some()
    } else {
        let rd8 = |at: usize| -> Option<i64> {
            let b: [u8; 8] = bytes.get(at..at + 8)?.try_into().ok()?;
            Some(i64::from_ne_bytes(b))
        };
        let rd2 = |at: usize| -> Option<i16> {
            let b: [u8; 2] = bytes.get(at..at + 2)?.try_into().ok()?;
            Some(i16::from_ne_bytes(b))
        };
        let size = |v: i64, max: usize| usize::try_from(v).ok().filter(|&x| x <= max);
        let parsed = (|| {
            let n = size(rd8(0)?, MAX_DB_INDEX)?;
            let p = size(i64::from(rd2(8)?), MAX_DEGREE)?;
            let rat = rd2(10)?;
            let dim = rd2(12)?;
            if !(0..=8).contains(&dim) {
                return None;
            }
            let mut at = 14;
            if version > 32 {
                let kt = rd8(at)?;
                let form = rd8(at + 8)?;
                if !(0..=4).contains(&kt) || !(0..=6).contains(&form) {
                    return None;
                }
                at += 16;
            }
            let per = 2 + usize::from(dim != 2) + usize::from(rat != 0);
            let doubles = (n + 1) * per + (n + p + 2);
            (bytes.len() >= at + 8 * doubles).then_some(())
        })();
        parsed.is_some()
    }
}

/// Whether a static op's parameters are inside the contract: `Join` has
/// `1..=MAX_SEGMENTS` segments with a NURB, of dimension 2 or 3 matching their data and
/// degree at most [`MAX_JOIN_DEGREE`], and a sense per segment when senses are given;
/// `Point` a finite point; `ReadDb` a stream [`db_ok`] accepts.
fn static_ok(op: &OpIn) -> bool {
    match op {
        OpIn::Join { segs, senses } => {
            !segs.is_empty()
                && segs.len() <= MAX_SEGMENTS
                && senses.as_ref().is_none_or(|v| v.len() >= segs.len())
                && segs.iter().all(|s| {
                    block_info(s, false).is_some_and(|c| {
                        c.has_nurb
                            && (2..=3).contains(&c.dim)
                            && c.three_d == (c.dim == 3)
                            && c.p <= MAX_JOIN_DEGREE
                    })
                })
        }
        OpIn::Point { p } => fin3(p),
        OpIn::ReadDb {
            dim,
            binary,
            version,
            db,
        } => {
            *dim <= MAX_DIM
                && *version <= 100
                && db_bytes(*binary, *version, db)
                    .is_ok_and(|b| b.len() <= MAX_DB_BYTES && db_ok(&b, !binary, *version))
        }
        _ => false,
    }
}

/// Whether a curve op's parameters (after `this`) are inside the contract:
///
/// - Ops other than `Repeated` need a NURB.
/// - `BBox`, `Reverse`, `Adjust`, `Degenerate`: intervals within [`MAX_REL_DIST`]
///   ranges of the curve's ([`interval_ok`]); `BBox` needs its interval inside the
///   curve's range (a few ulps of slack); `Adjust` needs `b - a` of at least `1e-6`
///   (relative to the knot magnitude).
/// - `Offset`: a single-span 3D curve without interior knots and a tolerance in
///   `[1e-6, 1]`.
/// - `IsLine`: at most [`MAX_SAMPLES`] samples, a non-negative tolerance.
/// - `Expert`: form `0..=2`, stride at most [`MAX_STRIDE`]; a dimension below 2 only
///   when upstream's own checks fail first (it writes past the stride otherwise).
/// - `Analytic`, `Polygon`: a finite interval. `Match`: another curve with a NURB.
/// - `Elevate`: at most [`MAX_NEW_DEGREE`]. `SetCanonical`: [`canonical_ok`].
/// - `SetCp`: form `0..=2`, finite point and weight.
fn op_ok(op: &OpIn, c: &CurveInfo) -> bool {
    if !c.has_nurb && !matches!(op, OpIn::Repeated { .. }) {
        return false;
    }
    match op {
        OpIn::Intersector | OpIn::Canonical | OpIn::C0 | OpIn::MaxDomain | OpIn::Unique => true,
        OpIn::BBox { a, b, .. } => {
            let Some((lo, hi)) = interval_ok(*a, *b, c) else {
                return false;
            };
            let (ka, kb) = c.range();
            lo >= ka - 1e-12 * (1.0 + ka.abs()) && hi <= kb + 1e-12 * (1.0 + kb.abs())
        }
        OpIn::Analytic { a, b } | OpIn::Polygon { a, b } => fin(*a) && fin(*b),
        OpIn::Offset { tol, n, d, .. } => {
            fin(*tol)
                && fin3(n)
                && fin(*d)
                && c.pts.len() == c.p + 1
                && c.three_d
                && (1e-6..=1.0).contains(tol)
        }
        OpIn::Repeated { tol } => fin(*tol),
        OpIn::IsLine { ns, tol } => *ns <= MAX_SAMPLES && fin(*tol) && *tol >= 0.0,
        OpIn::Degenerate { tol, ivl } => {
            let [x, y] = ivl.unwrap_or([0.0, 1.0]);
            fin(*tol) && interval_ok(x, y, c).is_some()
        }
        OpIn::Expert {
            form,
            start,
            end,
            stride,
        } => {
            if *form > 2 || *start > MAX_INDEX + 4 || *end > MAX_INDEX + 4 || *stride > MAX_STRIDE
            {
                return false;
            }
            let min_stride = c.dim + u64::from(*form != 0);
            let passes = start <= end && *end < c.pts.len() && *stride as u64 >= min_stride;
            !(passes && c.dim < 2)
        }
        OpIn::Match { other } => block_info(other, false).is_some_and(|o| o.has_nurb),
        OpIn::Elevate { deg } => *deg <= MAX_NEW_DEGREE,
        OpIn::Reverse { a, b } => interval_ok(*a, *b, c).is_some(),
        OpIn::SetCanonical { data } => canonical_ok(data),
        OpIn::SetCp { form, index, p, w } => {
            *form <= 2 && *index <= MAX_INDEX + 4 && fin3(p) && fin(*w)
        }
        OpIn::Adjust { a, b } => {
            let Some((lo, hi)) = interval_ok(*a, *b, c) else {
                return false;
            };
            let (ka, kb) = c.range();
            hi - lo >= 1e-6 * (1.0 + ka.abs().max(kb.abs()))
        }
        OpIn::Join { .. } | OpIn::Point { .. } | OpIn::ReadDb { .. } => false,
    }
}

/// The case is inside the input contract: `this` exactly for the curve ops, inside the
/// contract with the op's parameters ([`op_ok`]), or a static op's ([`static_ok`]).
fn in_contract(i: &Inputs) -> bool {
    let is_static = matches!(
        i.op,
        OpIn::Join { .. } | OpIn::Point { .. } | OpIn::ReadDb { .. }
    );
    match (&i.this, is_static) {
        (None, true) => static_ok(&i.op),
        (Some(t), false) => block_info(t, matches!(i.op, OpIn::Reverse { .. }))
            .is_some_and(|c| op_ok(&i.op, &c)),
        _ => false,
    }
}

/// A generated case inside the contract (redrawn up to 64 times).
fn gen_valid(rng: &mut Rng) -> Option<Inputs> {
    for _ in 0..64 {
        let i = gen_case(rng);
        if in_contract(&i) {
            return Some(i);
        }
    }
    None
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nurbs.b_spline_curve_p2"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_valid(rng)?).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let k = &Kernel::default();
        rust(k, &case.parse()?)
    }
}
