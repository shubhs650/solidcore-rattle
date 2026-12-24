// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `curve.line`: `SmLine`.
//!
//! Ported from upstream `source/SMLib/src/SmLine.cpp`; checked against its golden. Rust:
//! `solidcore::curve::line`.
//!
//! A case is a line construction (`make`) and a program of operations (`ops`) run on
//! that line in order; the Rust side produces a flat record (statuses `0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust
//! `InvalidInput`, `-1` for a Rust error upstream cannot produce), reported as the
//! values `rec`. A case whose Rust side reaches an unported unit is deferred as a
//! whole.
//!
//! Deferred cases: `IntersectWithEllipse` reaching `SmCurve::GlobalPointSolve`
//! (`curve.curve_p1`) and `AssertValid` below `SM_LEVEL_GIVEN`
//! (`SmCurve::AssertValid`, `curve.curve_p4`).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::fmt::Write as _;

use serde_json::Value;

use solidcore::curve::curve::Curve;
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::line::{BoundedLineOptions, Line, TessellationRequest};
use solidcore::geom::assert_array::{AssertArray, ObjectKey};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::global_solver::SolverOperation;
use solidcore::geom::solution_array::Solution;
use solidcore::geom::vector2d::Point2;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use solidcore::nurbs::b_spline_curve_n_lib::{InValueType, TrimMode};
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `curve.line` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct BSplineIn {
    dim: u32,
    p: usize,
    /// `[x, y, z, w]` as stored; `w` = `null` for a non-rational point.
    cpts: Vec<[Option<f64>; 4]>,
    knots: Vec<f64>,
}

impl ::serde::Serialize for BSplineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineIn", 4)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "p", "cpts", "knots"];
        let mut dim = None;
        let mut p = None;
        let mut cpts = None;
        let mut knots = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                _ => {}
            }
        }
        Ok(BSplineIn {
            dim: ::serde::de::required(dim, "dim")?,
            p: ::serde::de::required(p, "p")?,
            cpts: ::serde::de::required(cpts, "cpts")?,
            knots: ::serde::de::required(knots, "knots")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "p", "cpts", "knots"]))
    }
}

#[derive(Debug, Clone)]
struct BaseDbIn {
    n: i64,
    p: i16,
    rat: i16,
    dim: i16,
    kt: u64,
    form: u64,
    vals: Vec<f64>,
}

impl ::serde::Serialize for BaseDbIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BaseDbIn", 7)?;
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

impl<'de> ::serde::Deserialize<'de> for BaseDbIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["n", "p", "rat", "dim", "kt", "form", "vals"];
        let mut n = None;
        let mut p = None;
        let mut rat = None;
        let mut dim = None;
        let mut kt = None;
        let mut form = None;
        let mut vals = None;
        for __entry in ::serde::de::fields(__content, "struct BaseDbIn", __FIELDS)? {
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
        Ok(BaseDbIn {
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
struct LineDbIn {
    point: [f64; 3],
    vector: [f64; 3],
    domain: [f64; 2],
    scale: f64,
    inside_out: i32,
    base: BaseDbIn,
}

impl ::serde::Serialize for LineDbIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("LineDbIn", 6)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("vector", &self.vector)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("scale", &self.scale)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.serialize_field("base", &self.base)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for LineDbIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["point", "vector", "domain", "scale", "inside_out", "base"];
        let mut point = None;
        let mut vector = None;
        let mut domain = None;
        let mut scale = None;
        let mut inside_out = None;
        let mut base = None;
        for __entry in ::serde::de::fields(__content, "struct LineDbIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "vector" => ::serde::de::set(&mut vector, "vector", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                "base" => ::serde::de::set(&mut base, "base", __value)?,
                _ => {}
            }
        }
        Ok(LineDbIn {
            point: ::serde::de::required(point, "point")?,
            vector: ::serde::de::required(vector, "vector")?,
            domain: ::serde::de::required(domain, "domain")?,
            scale: ::serde::de::required(scale, "scale")?,
            inside_out: ::serde::de::required(inside_out, "inside_out")?,
            base: ::serde::de::required(base, "base")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["point", "vector", "domain", "scale", "inside_out", "base"]))
    }
}

#[derive(Debug, Clone)]
enum MakeIn {
    Default,
    Points {
        a: [f64; 3],
        b: [f64; 3],
        dim: u32,
    },
    Infinite {
        p: [f64; 3],
        v: [f64; 3],
        dim: u32,
        inside_out: bool,
    },
    Bounded {
        p: [f64; 3],
        v: [f64; 3],
        domain: [f64; 2],
        scale: f64,
        dim: u32,
        inside_out: bool,
        nurb: Option<BSplineIn>,
    },
    Segment {
        dim: u32,
        a: [f64; 3],
        b: [f64; 3],
        interval: Option<[f64; 2]>,
    },
    Canonical {
        p: [f64; 3],
        v: [f64; 3],
    },
    Read {
        dim: u32,
        version: u32,
        binary: bool,
        db: LineDbIn,
    },
}

impl ::serde::Serialize for MakeIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            MakeIn::Default => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 1)?;
                __state.serialize_field("kind", &"default")?;
                __state.end()
            }
            MakeIn::Points { a, b, dim } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 4)?;
                __state.serialize_field("kind", &"points")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("dim", dim)?;
                __state.end()
            }
            MakeIn::Infinite { p, v, dim, inside_out } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 5)?;
                __state.serialize_field("kind", &"infinite")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("inside_out", inside_out)?;
                __state.end()
            }
            MakeIn::Bounded { p, v, domain, scale, dim, inside_out, nurb } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 7 + usize::from(!Option::is_none(nurb)))?;
                __state.serialize_field("kind", &"bounded")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("domain", domain)?;
                __state.serialize_field("scale", scale)?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("inside_out", inside_out)?;
                if !Option::is_none(nurb) {
                    __state.serialize_field("nurb", nurb)?;
                }
                __state.end()
            }
            MakeIn::Segment { dim, a, b, interval } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 4 + usize::from(!Option::is_none(interval)))?;
                __state.serialize_field("kind", &"segment")?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                if !Option::is_none(interval) {
                    __state.serialize_field("interval", interval)?;
                }
                __state.end()
            }
            MakeIn::Canonical { p, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 3)?;
                __state.serialize_field("kind", &"canonical")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            MakeIn::Read { dim, version, binary, db } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 5)?;
                __state.serialize_field("kind", &"read")?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("version", version)?;
                __state.serialize_field("binary", binary)?;
                __state.serialize_field("db", db)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for MakeIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["default", "points", "infinite", "bounded", "segment", "canonical", "read"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum MakeIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "default" => Ok(MakeIn::Default),
            "points" => {
                const __FIELDS: &[&str] = &["a", "b", "dim"];
                let mut a = None;
                let mut b = None;
                let mut dim = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Points", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Points {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    dim: dim.unwrap_or_else(three),
                })
            }
            "infinite" => {
                const __FIELDS: &[&str] = &["p", "v", "dim", "inside_out"];
                let mut p = None;
                let mut v = None;
                let mut dim = None;
                let mut inside_out = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Infinite", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Infinite {
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                    dim: dim.unwrap_or_else(three),
                    inside_out: inside_out.unwrap_or_default(),
                })
            }
            "bounded" => {
                const __FIELDS: &[&str] = &["p", "v", "domain", "scale", "dim", "inside_out", "nurb"];
                let mut p = None;
                let mut v = None;
                let mut domain = None;
                let mut scale = None;
                let mut dim = None;
                let mut inside_out = None;
                let mut nurb = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Bounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                        "nurb" => ::serde::de::set(&mut nurb, "nurb", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Bounded {
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                    domain: ::serde::de::required(domain, "domain")?,
                    scale: scale.unwrap_or_else(unit_scale),
                    dim: dim.unwrap_or_else(three),
                    inside_out: inside_out.unwrap_or_default(),
                    nurb: nurb.unwrap_or_default(),
                })
            }
            "segment" => {
                const __FIELDS: &[&str] = &["dim", "a", "b", "interval"];
                let mut dim = None;
                let mut a = None;
                let mut b = None;
                let mut interval = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Segment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "interval" => ::serde::de::set(&mut interval, "interval", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Segment {
                    dim: dim.unwrap_or_else(three),
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    interval: interval.unwrap_or_default(),
                })
            }
            "canonical" => {
                const __FIELDS: &[&str] = &["p", "v"];
                let mut p = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Canonical", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Canonical {
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "read" => {
                const __FIELDS: &[&str] = &["dim", "version", "binary", "db"];
                let mut dim = None;
                let mut version = None;
                let mut binary = None;
                let mut db = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Read", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "version" => ::serde::de::set(&mut version, "version", __value)?,
                        "binary" => ::serde::de::set(&mut binary, "binary", __value)?,
                        "db" => ::serde::de::set(&mut db, "db", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Read {
                    dim: dim.unwrap_or_else(three),
                    version: ::serde::de::required(version, "version")?,
                    binary: ::serde::de::required(binary, "binary")?,
                    db: ::serde::de::required(db, "db")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn three() -> u32 {
    3
}

fn unit_scale() -> f64 {
    1.0
}

/// An interval operand: `"nat"`, `"step"` or `[a, b]`.
#[derive(Debug, Clone, Copy)]
enum IvlIn {
    Named(IvlName),
    Explicit([f64; 2]),
}

impl ::serde::Serialize for IvlIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            IvlIn::Named(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            IvlIn::Explicit(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for IvlIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __named(__content: ::serde::de::Content) -> ::std::result::Result<IvlIn, ::serde::de::ContentError> {
            Ok(IvlIn::Named(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __named(__content.clone()) {
            return Ok(__value);
        }
        fn __explicit(__content: ::serde::de::Content) -> ::std::result::Result<IvlIn, ::serde::de::ContentError> {
            Ok(IvlIn::Explicit(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __explicit(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("IvlIn"))
    }
}

#[derive(Debug, Clone, Copy)]
enum IvlName {
    Nat,
    Step,
}

impl ::serde::Serialize for IvlName {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            IvlName::Nat => __serializer.serialize_unit_variant("IvlName", 0, "nat"),
            IvlName::Step => __serializer.serialize_unit_variant("IvlName", 1, "step"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for IvlName {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["nat", "step"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "nat" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(IvlName::Nat)
            }
            "step" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(IvlName::Step)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

const NAT: IvlIn = IvlIn::Named(IvlName::Nat);
const STEP: IvlIn = IvlIn::Named(IvlName::Step);

#[derive(Debug, Clone)]
enum OpIn {
    State,
    Evaluate {
        t: f64,
        n: usize,
    },
    EvaluateStep {
        t: f64,
        n: usize,
    },
    EvaluatePoint {
        t: f64,
    },
    ToStep {
        t: f64,
    },
    ToNurbs {
        t: f64,
    },
    IsLine,
    Queries,
    IsDegenerate {
        tol: f64,
        ivl: Option<IvlIn>,
    },
    DomainBoundary {
        dom: [f64; 4],
        tol: f64,
    },
    ApproxLength {
        ivl: IvlIn,
        turn: bool,
    },
    Length {
        ivl: IvlIn,
    },
    Ends,
    BBox {
        ivl: IvlIn,
        flags: u8,
    },
    TightBBox {
        ivl: IvlIn,
    },
    Tessellate {
        ivl: IvlIn,
        nseg: u32,
        flags: u8,
    },
    Drop {
        ivl: IvlIn,
        sop: u8,
        p: [f64; 3],
        tol: f64,
        target: Option<f64>,
    },
    Gps {
        ivl: IvlIn,
        sop: u8,
        p: [f64; 3],
        tol: f64,
    },
    StepInversion {
        p: [f64; 3],
    },
    IntersectLine {
        ivl: IvlIn,
        other: Option<Box<MakeIn>>,
        other_ivl: IvlIn,
        tol: f64,
    },
    IntersectEllipse {
        ivl: IvlIn,
        frame: [[f64; 3]; 3],
        domain: [f64; 2],
        radii: [f64; 2],
        tol: f64,
    },
    Join {
        end_this: u8,
        other_line: Option<Box<MakeIn>>,
        other_bspline: Option<BSplineIn>,
        end_other: u8,
        tol: Option<f64>,
    },
    Adjust {
        ivl: IvlIn,
    },
    To2d,
    To3d,
    Offset {
        n: [f64; 3],
        d: f64,
    },
    Refresh,
    Reverse {
        ivl: IvlIn,
    },
    Transform {
        frame: [[f64; 3]; 3],
        scale: Option<[f64; 3]>,
    },
    Deform {
        start: Option<[f64; 3]>,
        end: Option<[f64; 3]>,
        want_new: bool,
        start_tan: Option<[f64; 3]>,
        start_type: u8,
        end_tan: Option<[f64; 3]>,
        end_type: u8,
    },
    Trim {
        ivl: IvlIn,
        mode: u8,
    },
    EditParam {
        ivl: IvlIn,
    },
    Eq {
        other: Option<Box<MakeIn>>,
    },
    Copy,
    Analytic {
        ivl: IvlIn,
    },
    Assert {
        given: bool,
        with_list: bool,
    },
    KindOf {
        t: u32,
    },
    Canonical,
    SetScale {
        s: f64,
    },
    SetDomain {
        a: f64,
        b: f64,
    },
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
            OpIn::Evaluate { t, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"evaluate")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            OpIn::EvaluateStep { t, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"evaluate_step")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            OpIn::EvaluatePoint { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"evaluate_point")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::ToStep { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"to_step")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::ToNurbs { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"to_nurbs")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::IsLine => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"is_line")?;
                __state.end()
            }
            OpIn::Queries => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"queries")?;
                __state.end()
            }
            OpIn::IsDegenerate { tol, ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2 + usize::from(!Option::is_none(ivl)))?;
                __state.serialize_field("op", &"is_degenerate")?;
                __state.serialize_field("tol", tol)?;
                if !Option::is_none(ivl) {
                    __state.serialize_field("ivl", ivl)?;
                }
                __state.end()
            }
            OpIn::DomainBoundary { dom, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"domain_boundary")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::ApproxLength { ivl, turn } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"approx_length")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("turn", turn)?;
                __state.end()
            }
            OpIn::Length { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"length")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Ends => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"ends")?;
                __state.end()
            }
            OpIn::BBox { ivl, flags } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"bbox")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("flags", flags)?;
                __state.end()
            }
            OpIn::TightBBox { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"tight_bbox")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Tessellate { ivl, nseg, flags } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"tessellate")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("nseg", nseg)?;
                __state.serialize_field("flags", flags)?;
                __state.end()
            }
            OpIn::Drop { ivl, sop, p, tol, target } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5 + usize::from(!Option::is_none(target)))?;
                __state.serialize_field("op", &"drop")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                if !Option::is_none(target) {
                    __state.serialize_field("target", target)?;
                }
                __state.end()
            }
            OpIn::Gps { ivl, sop, p, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"gps")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::StepInversion { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"step_inversion")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::IntersectLine { ivl, other, other_ivl, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4 + usize::from(!Option::is_none(other)))?;
                __state.serialize_field("op", &"intersect_line")?;
                __state.serialize_field("ivl", ivl)?;
                if !Option::is_none(other) {
                    __state.serialize_field("other", other)?;
                }
                __state.serialize_field("other_ivl", other_ivl)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::IntersectEllipse { ivl, frame, domain, radii, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"intersect_ellipse")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("domain", domain)?;
                __state.serialize_field("radii", radii)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Join { end_this, other_line, other_bspline, end_other, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3 + usize::from(!Option::is_none(other_line)) + usize::from(!Option::is_none(other_bspline)) + usize::from(!Option::is_none(tol)))?;
                __state.serialize_field("op", &"join")?;
                __state.serialize_field("end_this", end_this)?;
                if !Option::is_none(other_line) {
                    __state.serialize_field("other_line", other_line)?;
                }
                if !Option::is_none(other_bspline) {
                    __state.serialize_field("other_bspline", other_bspline)?;
                }
                __state.serialize_field("end_other", end_other)?;
                if !Option::is_none(tol) {
                    __state.serialize_field("tol", tol)?;
                }
                __state.end()
            }
            OpIn::Adjust { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"adjust")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::To2d => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"to_2d")?;
                __state.end()
            }
            OpIn::To3d => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"to_3d")?;
                __state.end()
            }
            OpIn::Offset { n, d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"offset")?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("d", d)?;
                __state.end()
            }
            OpIn::Refresh => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"refresh")?;
                __state.end()
            }
            OpIn::Reverse { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"reverse")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Transform { frame, scale } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2 + usize::from(!Option::is_none(scale)))?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("frame", frame)?;
                if !Option::is_none(scale) {
                    __state.serialize_field("scale", scale)?;
                }
                __state.end()
            }
            OpIn::Deform { start, end, want_new, start_tan, start_type, end_tan, end_type } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4 + usize::from(!Option::is_none(start)) + usize::from(!Option::is_none(end)) + usize::from(!Option::is_none(start_tan)) + usize::from(!Option::is_none(end_tan)))?;
                __state.serialize_field("op", &"deform")?;
                if !Option::is_none(start) {
                    __state.serialize_field("start", start)?;
                }
                if !Option::is_none(end) {
                    __state.serialize_field("end", end)?;
                }
                __state.serialize_field("want_new", want_new)?;
                if !Option::is_none(start_tan) {
                    __state.serialize_field("start_tan", start_tan)?;
                }
                __state.serialize_field("start_type", start_type)?;
                if !Option::is_none(end_tan) {
                    __state.serialize_field("end_tan", end_tan)?;
                }
                __state.serialize_field("end_type", end_type)?;
                __state.end()
            }
            OpIn::Trim { ivl, mode } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"trim")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("mode", mode)?;
                __state.end()
            }
            OpIn::EditParam { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"edit_param")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Eq { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1 + usize::from(!Option::is_none(other)))?;
                __state.serialize_field("op", &"eq")?;
                if !Option::is_none(other) {
                    __state.serialize_field("other", other)?;
                }
                __state.end()
            }
            OpIn::Copy => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"copy")?;
                __state.end()
            }
            OpIn::Analytic { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"analytic")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Assert { given, with_list } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"assert")?;
                __state.serialize_field("given", given)?;
                __state.serialize_field("with_list", with_list)?;
                __state.end()
            }
            OpIn::KindOf { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"kind_of")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Canonical => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"canonical")?;
                __state.end()
            }
            OpIn::SetScale { s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"set_scale")?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            OpIn::SetDomain { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_domain")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["state", "evaluate", "evaluate_step", "evaluate_point", "to_step", "to_nurbs", "is_line", "queries", "is_degenerate", "domain_boundary", "approx_length", "length", "ends", "bbox", "tight_bbox", "tessellate", "drop", "gps", "step_inversion", "intersect_line", "intersect_ellipse", "join", "adjust", "to_2d", "to_3d", "offset", "refresh", "reverse", "transform", "deform", "trim", "edit_param", "eq", "copy", "analytic", "assert", "kind_of", "canonical", "set_scale", "set_domain"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "state" => Ok(OpIn::State),
            "evaluate" => {
                const __FIELDS: &[&str] = &["t", "n"];
                let mut t = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Evaluate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Evaluate {
                    t: ::serde::de::required(t, "t")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "evaluate_step" => {
                const __FIELDS: &[&str] = &["t", "n"];
                let mut t = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvaluateStep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvaluateStep {
                    t: ::serde::de::required(t, "t")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "evaluate_point" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvaluatePoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvaluatePoint {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "to_step" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ToStep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ToStep {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "to_nurbs" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ToNurbs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ToNurbs {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "is_line" => Ok(OpIn::IsLine),
            "queries" => Ok(OpIn::Queries),
            "is_degenerate" => {
                const __FIELDS: &[&str] = &["tol", "ivl"];
                let mut tol = None;
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IsDegenerate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IsDegenerate {
                    tol: ::serde::de::required(tol, "tol")?,
                    ivl: ivl.unwrap_or_default(),
                })
            }
            "domain_boundary" => {
                const __FIELDS: &[&str] = &["dom", "tol"];
                let mut dom = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::DomainBoundary", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::DomainBoundary {
                    dom: ::serde::de::required(dom, "dom")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "approx_length" => {
                const __FIELDS: &[&str] = &["ivl", "turn"];
                let mut ivl = None;
                let mut turn = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ApproxLength", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "turn" => ::serde::de::set(&mut turn, "turn", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ApproxLength {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    turn: ::serde::de::required(turn, "turn")?,
                })
            }
            "length" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Length", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Length {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "ends" => Ok(OpIn::Ends),
            "bbox" => {
                const __FIELDS: &[&str] = &["ivl", "flags"];
                let mut ivl = None;
                let mut flags = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::BBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "flags" => ::serde::de::set(&mut flags, "flags", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::BBox {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    flags: ::serde::de::required(flags, "flags")?,
                })
            }
            "tight_bbox" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TightBBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TightBBox {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "tessellate" => {
                const __FIELDS: &[&str] = &["ivl", "nseg", "flags"];
                let mut ivl = None;
                let mut nseg = None;
                let mut flags = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Tessellate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "nseg" => ::serde::de::set(&mut nseg, "nseg", __value)?,
                        "flags" => ::serde::de::set(&mut flags, "flags", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Tessellate {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    nseg: ::serde::de::required(nseg, "nseg")?,
                    flags: ::serde::de::required(flags, "flags")?,
                })
            }
            "drop" => {
                const __FIELDS: &[&str] = &["ivl", "sop", "p", "tol", "target"];
                let mut ivl = None;
                let mut sop = None;
                let mut p = None;
                let mut tol = None;
                let mut target = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Drop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "target" => ::serde::de::set(&mut target, "target", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Drop {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    target: target.unwrap_or_default(),
                })
            }
            "gps" => {
                const __FIELDS: &[&str] = &["ivl", "sop", "p", "tol"];
                let mut ivl = None;
                let mut sop = None;
                let mut p = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Gps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Gps {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "step_inversion" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::StepInversion", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::StepInversion {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "intersect_line" => {
                const __FIELDS: &[&str] = &["ivl", "other", "other_ivl", "tol"];
                let mut ivl = None;
                let mut other = None;
                let mut other_ivl = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IntersectLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "other_ivl" => ::serde::de::set(&mut other_ivl, "other_ivl", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IntersectLine {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    other: other.unwrap_or_default(),
                    other_ivl: ::serde::de::required(other_ivl, "other_ivl")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "intersect_ellipse" => {
                const __FIELDS: &[&str] = &["ivl", "frame", "domain", "radii", "tol"];
                let mut ivl = None;
                let mut frame = None;
                let mut domain = None;
                let mut radii = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IntersectEllipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                        "radii" => ::serde::de::set(&mut radii, "radii", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IntersectEllipse {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    frame: ::serde::de::required(frame, "frame")?,
                    domain: ::serde::de::required(domain, "domain")?,
                    radii: ::serde::de::required(radii, "radii")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "join" => {
                const __FIELDS: &[&str] = &["end_this", "other_line", "other_bspline", "end_other", "tol"];
                let mut end_this = None;
                let mut other_line = None;
                let mut other_bspline = None;
                let mut end_other = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Join", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "end_this" => ::serde::de::set(&mut end_this, "end_this", __value)?,
                        "other_line" => ::serde::de::set(&mut other_line, "other_line", __value)?,
                        "other_bspline" => ::serde::de::set(&mut other_bspline, "other_bspline", __value)?,
                        "end_other" => ::serde::de::set(&mut end_other, "end_other", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Join {
                    end_this: ::serde::de::required(end_this, "end_this")?,
                    other_line: other_line.unwrap_or_default(),
                    other_bspline: other_bspline.unwrap_or_default(),
                    end_other: ::serde::de::required(end_other, "end_other")?,
                    tol: tol.unwrap_or_default(),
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
            "to_2d" => Ok(OpIn::To2d),
            "to_3d" => Ok(OpIn::To3d),
            "offset" => {
                const __FIELDS: &[&str] = &["n", "d"];
                let mut n = None;
                let mut d = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Offset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Offset {
                    n: ::serde::de::required(n, "n")?,
                    d: ::serde::de::required(d, "d")?,
                })
            }
            "refresh" => Ok(OpIn::Refresh),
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
                const __FIELDS: &[&str] = &["frame", "scale"];
                let mut frame = None;
                let mut scale = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Transform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Transform {
                    frame: ::serde::de::required(frame, "frame")?,
                    scale: scale.unwrap_or_default(),
                })
            }
            "deform" => {
                const __FIELDS: &[&str] = &["start", "end", "want_new", "start_tan", "start_type", "end_tan", "end_type"];
                let mut start = None;
                let mut end = None;
                let mut want_new = None;
                let mut start_tan = None;
                let mut start_type = None;
                let mut end_tan = None;
                let mut end_type = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Deform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        "want_new" => ::serde::de::set(&mut want_new, "want_new", __value)?,
                        "start_tan" => ::serde::de::set(&mut start_tan, "start_tan", __value)?,
                        "start_type" => ::serde::de::set(&mut start_type, "start_type", __value)?,
                        "end_tan" => ::serde::de::set(&mut end_tan, "end_tan", __value)?,
                        "end_type" => ::serde::de::set(&mut end_type, "end_type", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Deform {
                    start: start.unwrap_or_default(),
                    end: end.unwrap_or_default(),
                    want_new: ::serde::de::required(want_new, "want_new")?,
                    start_tan: start_tan.unwrap_or_default(),
                    start_type: ::serde::de::required(start_type, "start_type")?,
                    end_tan: end_tan.unwrap_or_default(),
                    end_type: ::serde::de::required(end_type, "end_type")?,
                })
            }
            "trim" => {
                const __FIELDS: &[&str] = &["ivl", "mode"];
                let mut ivl = None;
                let mut mode = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Trim", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "mode" => ::serde::de::set(&mut mode, "mode", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Trim {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    mode: ::serde::de::required(mode, "mode")?,
                })
            }
            "edit_param" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EditParam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EditParam {
                    ivl: ::serde::de::required(ivl, "ivl")?,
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
                    other: other.unwrap_or_default(),
                })
            }
            "copy" => Ok(OpIn::Copy),
            "analytic" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Analytic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Analytic {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "assert" => {
                const __FIELDS: &[&str] = &["given", "with_list"];
                let mut given = None;
                let mut with_list = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Assert", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "given" => ::serde::de::set(&mut given, "given", __value)?,
                        "with_list" => ::serde::de::set(&mut with_list, "with_list", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Assert {
                    given: ::serde::de::required(given, "given")?,
                    with_list: ::serde::de::required(with_list, "with_list")?,
                })
            }
            "kind_of" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::KindOf", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::KindOf {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "canonical" => Ok(OpIn::Canonical),
            "set_scale" => {
                const __FIELDS: &[&str] = &["s"];
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetScale", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetScale {
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "set_domain" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetDomain", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetDomain {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    make: MakeIn,
    ops: Vec<OpIn>,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 2)?;
        __state.serialize_field("make", &self.make)?;
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["make", "ops"];
        let mut make = None;
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "make" => ::serde::de::set(&mut make, "make", __value)?,
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            make: ::serde::de::required(make, "make")?,
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["make", "ops"]))
    }
}

// ---- the database record ---------------------------------------------------------

/// The stream bytes of `db` as `SmLine::WriteToDB` writes them (ASCII: one group per
/// line, values as `{:.17e}`; binary: native-endian values). The fields are written as
/// they are, so a record with inconsistent sizes reaches the reader as hostile input.
fn line_db_bytes(db: &LineDbIn, binary: bool, version: u64) -> Vec<u8> {
    let b = &db.base;
    let per = 2 + usize::from(b.dim != 2) + usize::from(b.rat != 0);
    let n_pts = usize::try_from(b.n.saturating_add(1)).unwrap_or(0);
    if binary {
        let mut o = Vec::new();
        for x in db.point.iter().chain(db.vector.iter()).chain(db.domain.iter()) {
            o.extend_from_slice(&x.to_ne_bytes());
        }
        o.extend_from_slice(&db.scale.to_ne_bytes());
        o.extend_from_slice(&db.inside_out.to_ne_bytes());
        o.extend_from_slice(&b.n.to_ne_bytes());
        o.extend_from_slice(&b.p.to_ne_bytes());
        o.extend_from_slice(&b.rat.to_ne_bytes());
        o.extend_from_slice(&b.dim.to_ne_bytes());
        if version > 32 {
            o.extend_from_slice(&b.kt.to_ne_bytes());
            o.extend_from_slice(&b.form.to_ne_bytes());
        }
        for x in &b.vals {
            o.extend_from_slice(&x.to_ne_bytes());
        }
        o
    } else {
        let f = |x: &f64| format!("{x:.17e}");
        let mut t = String::new();
        let line = |t: &mut String, xs: &[f64]| {
            let s: Vec<String> = xs.iter().map(f).collect();
            t.push_str(&s.join(" "));
            t.push('\n');
        };
        line(&mut t, &db.point);
        line(&mut t, &db.vector);
        line(&mut t, &db.domain);
        line(&mut t, &[db.scale]);
        let _ = writeln!(t, "{}", db.inside_out);
        let _ = write!(t, "{}\n{}\n{}\n{}\n", b.n, b.p, b.rat, b.dim);
        if version > 32 {
            let _ = write!(t, "{}\n{}\n", b.kt, b.form);
        }
        let (pts, knots) = b.vals.split_at(n_pts.saturating_mul(per).min(b.vals.len()));
        for c in pts.chunks(per) {
            line(&mut t, c);
        }
        for k in knots {
            line(&mut t, &[*k]);
        }
        t.into_bytes()
    }
}

fn to_output(rec: Vec<f64>) -> Output {
    Output::new().values("rec", rec)
}

// ---- Rust side --------------------------------------------------------------------

fn b(x: bool) -> f64 {
    if x {
        1.0
    } else {
        0.0
    }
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

/// A failed Rust operation: the whole case is deferred, or the op has a status.
enum Fail {
    Deferred(Box<Output>),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// `Ok(v)`, an op status (pushed, `None`), or a deferral.
fn st<T>(o: &mut Vec<f64>, r: solidcore::Result<T>) -> Result<Option<T>, Fail> {
    match r {
        Ok(v) => {
            o.push(0.0);
            Ok(Some(v))
        }
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return Err(Fail::Deferred(Box::new(d)));
            }
            o.push(status(&e));
            Ok(None)
        }
    }
}

fn put_vec(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_ivl(o: &mut Vec<f64>, e: &Extent1d) {
    o.extend([e.min(), e.max()]);
}

fn put_nurb(o: &mut Vec<f64>, c: &BSplineCurve) {
    o.extend([f64::from(c.knot_type() as i32), f64::from(c.form() as i32)]);
    match c.gw_nurb() {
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

fn put_line(o: &mut Vec<f64>, l: &Line) {
    o.extend([l.type_code() as f64, l.dim() as f64]);
    put_vec(o, l.line_point());
    put_vec(o, l.line_vector());
    put_ivl(o, &l.step_interval());
    o.extend([l.line_scale(), b(l.inside_out())]);
    put_nurb(o, l.base());
    put_ivl(o, &l.natural_interval());
}

fn put_sols(o: &mut Vec<f64>, sols: &[Solution<i64>]) {
    o.push(sols.len() as f64);
    for s in sols {
        let id = |x: Option<i64>| x.map_or(-1.0, |v| v as f64);
        o.extend([
            f64::from(s.solution_type as i32),
            s.num_variables as f64,
            s.num_objects as f64,
            id(s.objects[0]),
            id(s.objects[1]),
            s.start.solution_value,
            s.start.parameters[0],
            s.start.parameters[1],
            s.end.solution_value,
            s.end.parameters[0],
            s.end.parameters[1],
        ]);
    }
}

fn put_chars(o: &mut Vec<f64>, s: &str) {
    o.extend(s.bytes().map(f64::from));
}

fn rust_bspline(c: &BSplineIn) -> Result<BSplineCurve, HarnessError> {
    // a missing coordinate is 0, a missing weight `NOW` (a non-rational point)
    let pw: Vec<CPoint> = c
        .cpts
        .iter()
        .map(|q| CPoint {
            x: q[0].unwrap_or(0.0),
            y: q[1].unwrap_or(0.0),
            z: q[2].unwrap_or(0.0),
            w: q[3].unwrap_or(NOW),
        })
        .collect();
    let n = pw.len().checked_sub(1).ok_or_else(|| harness("empty B-spline"))?;
    let m = c.knots.len().checked_sub(1).ok_or_else(|| harness("no knots"))?;
    BSplineCurve::from_data(u64::from(c.dim), n, m, c.p, &pw, &c.knots)
        .map_err(|e| harness(format!("B-spline: {e}")))
}

/// Builds a line; `Err(status)` when the construction fails.
fn rust_make(m: &MakeIn) -> Result<Result<Line, f64>, Fail> {
    Ok(match m {
        MakeIn::Default => Ok(Line::default()),
        MakeIn::Points { a, b, dim } => Ok(Line::from_points(v3(*a), v3(*b), u64::from(*dim))),
        MakeIn::Infinite {
            p,
            v,
            dim,
            inside_out,
        } => Ok(Line::infinite(v3(*p), v3(*v), u64::from(*dim), *inside_out)),
        MakeIn::Bounded {
            p,
            v,
            domain,
            scale,
            dim,
            inside_out,
            nurb,
        } => {
            let nurb = nurb.as_ref().map(rust_bspline).transpose()?;
            Ok(Line::bounded(
                v3(*p),
                v3(*v),
                &Extent1d::from_min_max(domain[0], domain[1]),
                &BoundedLineOptions {
                    scale: *scale,
                    dim: u64::from(*dim),
                    nurb: nurb.as_ref(),
                    inside_out: *inside_out,
                },
            ))
        }
        MakeIn::Segment { dim, a, b, interval } => {
            let ivl = interval.map(|[x, y]| Extent1d::from_min_max(x, y));
            let mut o = Vec::new();
            match st(
                &mut o,
                Line::create_line_segment(u64::from(*dim), v3(*a), v3(*b), ivl.as_ref()),
            )? {
                Some(l) => Ok(l),
                None => Err(o.first().copied().unwrap_or(-1.0)),
            }
        }
        MakeIn::Canonical { p, v } => Ok(Line::create_canonical(v3(*p), v3(*v))),
        MakeIn::Read {
            dim,
            version,
            binary,
            db,
        } => {
            let bytes = line_db_bytes(db, *binary, u64::from(*version));
            let mut reader = DatabaseReader::new();
            reader.open_for_read(
                bytes,
                if *binary {
                    FileType::Binary
                } else {
                    FileType::Ascii
                },
            );
            let mut o = Vec::new();
            match st(
                &mut o,
                Line::read_from_db(&mut reader, u64::from(*dim), u64::from(*version)),
            )? {
                Some(l) => Ok(l),
                None => Err(o.first().copied().unwrap_or(-1.0)),
            }
        }
    })
}

fn ivl_of(l: &Line, i: IvlIn) -> Extent1d {
    match i {
        IvlIn::Named(IvlName::Nat) => l.natural_interval(),
        IvlIn::Named(IvlName::Step) => l.step_interval(),
        IvlIn::Explicit([a, c]) => Extent1d::from_min_max(a, c),
    }
}

fn sop(code: u8) -> Result<SolverOperation, HarnessError> {
    SolverOperation::from_code(i32::from(code)).ok_or_else(|| harness("solver operation"))
}

fn in_value(code: u8) -> Result<InValueType, HarnessError> {
    Ok(match code {
        0 => InValueType::Specified,
        1 => InValueType::Same,
        2 => InValueType::Unconstrained,
        _ => return Err(harness("in value type")),
    })
}

fn other_line(m: &MakeIn) -> Result<Line, Fail> {
    rust_make(m)?.map_err(|_| Fail::Harness(harness("other line construction failed")))
}

#[allow(clippy::too_many_lines)]
fn rust_op(op: &OpIn, a: &mut Line, o: &mut Vec<f64>) -> Result<(), Fail> {
    match op {
        OpIn::State => {
            o.push(0.0);
            put_line(o, a);
        }
        OpIn::Evaluate { t, n } => {
            o.push(0.0);
            for v in a.evaluate(*t, *n) {
                put_vec(o, v);
            }
        }
        OpIn::EvaluateStep { t, n } => {
            o.push(0.0);
            for v in a.evaluate_step(*t, *n) {
                put_vec(o, v);
            }
        }
        OpIn::EvaluatePoint { t } => {
            o.push(0.0);
            put_vec(o, a.evaluate_point(*t));
        }
        OpIn::ToStep { t } => o.extend([0.0, a.convert_t_from_nurbs_to_step(*t)]),
        OpIn::ToNurbs { t } => o.extend([0.0, a.convert_t_from_step_to_nurbs(*t)]),
        OpIn::IsLine => {
            let (p, v) = a.is_line();
            o.extend([0.0, 1.0]);
            put_vec(o, p);
            put_vec(o, v);
        }
        OpIn::Queries => {
            let nat = a.natural_interval();
            o.extend([
                0.0,
                b(a.is_bounded()),
                b(a.is_analytic()),
                b(a.is_closed(&nat, 0.0)),
                b(a.is_arc(5, 0.0)),
                a.degree() as f64,
                a.number_natural_knots() as f64,
            ]);
            put_ivl(o, &a.max_analytic_domain());
            put_ivl(o, &a.step_interval());
            o.push(a.type_code() as f64);
            put_chars(o, a.type_string());
            o.push(-1.0);
            put_chars(o, a.class_string());
        }
        OpIn::IsDegenerate { tol, ivl } => {
            let i = ivl.map(|i| ivl_of(a, i));
            o.extend([0.0, b(a.is_degenerate(*tol, i.as_ref()))]);
        }
        OpIn::DomainBoundary { dom, tol } => {
            let d = Extent2d::from_points(Point2::new(dom[0], dom[1]), Point2::new(dom[2], dom[3]));
            o.extend([0.0, f64::from(a.is_domain_boundary(&d, *tol) as i32)]);
        }
        OpIn::ApproxLength { ivl, turn } => {
            let (len, ang) = a.approximate_length(&ivl_of(a, *ivl), *turn);
            o.extend([0.0, len, ang.unwrap_or(-7.0)]);
        }
        OpIn::Length { ivl } => o.extend([0.0, a.length(&ivl_of(a, *ivl))]),
        OpIn::Ends => {
            if let Some(e) = st(o, a.ends())? {
                put_vec(o, e.start);
                put_vec(o, e.end);
                o.extend([e.start_weight, e.end_weight]);
            }
        }
        OpIn::BBox { ivl, flags } => {
            let boxes = a.calculate_bounding_box(
                &ivl_of(a, *ivl),
                BoundingBoxRequest {
                    normal: flags & 1 != 0,
                    pseudo: flags & 2 != 0,
                    polar: flags & 4 != 0,
                },
            );
            o.push(0.0);
            put_boxes(o, &boxes);
        }
        OpIn::TightBBox { ivl } => {
            let boxes = BoundingBoxes {
                normal: a.calculate_tight_bounding_box(&ivl_of(a, *ivl)),
                ..BoundingBoxes::default()
            };
            o.push(0.0);
            put_boxes(o, &boxes);
        }
        OpIn::Tessellate { ivl, nseg, flags } => {
            let r = a.tessellate(
                &ivl_of(a, *ivl),
                u64::from(*nseg),
                TessellationRequest {
                    parameters: flags & 1 != 0,
                    points: flags & 2 != 0,
                    tangents: flags & 4 != 0,
                },
            );
            if let Some(t) = st(o, r)? {
                if flags & 1 != 0 {
                    o.push(t.parameters.len() as f64);
                    o.extend_from_slice(&t.parameters);
                }
                if flags & 2 != 0 {
                    o.push(t.points.len() as f64);
                    for p in &t.points {
                        put_vec(o, *p);
                    }
                }
                if flags & 4 != 0 {
                    o.push(t.tangents.len() as f64);
                    for p in &t.tangents {
                        put_vec(o, *p);
                    }
                }
            }
        }
        OpIn::Drop {
            ivl,
            sop: s,
            p,
            tol,
            target,
        } => {
            let r = a.drop_point_fast(&ivl_of(a, *ivl), sop(*s)?, v3(*p), *tol, *target, Some(0i64));
            if let Some(sols) = st(o, r)? {
                put_sols(o, &sols);
            }
        }
        OpIn::Gps {
            ivl,
            sop: s,
            p,
            tol,
        } => {
            let sols = a.global_point_solve_step(&ivl_of(a, *ivl), sop(*s)?, v3(*p), *tol, Some(0i64));
            o.push(0.0);
            put_sols(o, &sols);
        }
        OpIn::StepInversion { p } => {
            let (t, loc) = a.step_inversion(v3(*p));
            o.extend([0.0, t, f64::from(loc as i32)]);
        }
        OpIn::IntersectLine {
            ivl,
            other,
            other_ivl,
            tol,
        } => {
            let i = ivl_of(a, *ivl);
            let r = if let Some(m) = other {
                let bl = other_line(m)?;
                let oi = ivl_of(&bl, *other_ivl);
                a.intersect_with_line(&i, &bl, &oi, *tol, Some(0i64), Some(1i64))
            } else {
                let aa: &Line = a;
                let oi = ivl_of(aa, *other_ivl);
                aa.intersect_with_line(&i, aa, &oi, *tol, Some(0i64), Some(1i64))
            };
            if let Some(r) = st(o, r)? {
                o.push(b(r.needs_more_intersections));
                put_sols(o, &r.solutions);
            }
        }
        OpIn::IntersectEllipse {
            ivl,
            frame,
            domain,
            radii,
            tol,
        } => {
            let i = ivl_of(a, *ivl);
            let k = Kernel::default();
            let e = Ellipse::new(
                &k,
                v3(frame[0]),
                v3(frame[1]),
                v3(frame[2]),
                Extent1d::from_min_max(domain[0], domain[1]),
                radii[0],
                radii[1],
                &EllipseOptions::default(),
            );
            let e = e.map_err(|err| match Output::unported(&err) {
                Some(d) => Fail::Deferred(Box::new(d)),
                None => Fail::Harness(harness(err.to_string())),
            })?;
            let ei = e.base().natural_interval();
            let r = a.intersect_with_ellipse::<i64>(&Kernel::default(), &i, &e, &ei, *tol, 0.0, Some(0), Some(1));
            if let Some(r) = st(o, r)? {
                o.push(b(r.needs_more_intersections));
                put_sols(o, &r.solutions);
            }
        }
        OpIn::Join {
            end_this,
            other_line: ol,
            other_bspline,
            end_other,
            tol,
        } => {
            let other = match (ol, other_bspline) {
                (Some(m), None) => Curve::from(other_line(m)?),
                (None, Some(c)) => Curve::from(rust_bspline(c)?),
                _ => return Err(Fail::Harness(harness("join needs one other curve"))),
            };
            let r = a.join_with(u64::from(*end_this), &other, u64::from(*end_other), *tol);
            st(o, r)?;
        }
        OpIn::Adjust { ivl } => {
            let i = ivl_of(a, *ivl);
            st(o, a.adjust_step_interval(&i))?;
        }
        OpIn::To2d => {
            st(o, a.convert_to_2d())?;
        }
        OpIn::To3d => {
            st(o, a.convert_to_3d())?;
        }
        OpIn::Offset { n, d } => {
            if let Some((l, gap)) = st(o, a.create_simple_offset(v3(*n), *d))? {
                o.push(gap);
                put_line(o, &l);
            }
        }
        OpIn::Refresh => {
            st(o, a.refresh_analytics())?;
        }
        OpIn::Reverse { ivl } => {
            let i = ivl_of(a, *ivl);
            let n = a.reverse_parameterization(&i);
            o.push(0.0);
            put_ivl(o, &n);
        }
        OpIn::Transform { frame, scale } => {
            let f = Axis2Placement::new(v3(frame[0]), v3(frame[1]), v3(frame[2]));
            st(o, a.transform(&f, scale.map(v3)))?;
        }
        OpIn::Deform {
            start,
            end,
            want_new,
            start_tan,
            start_type,
            end_tan,
            end_type,
        } => {
            let r = a.deform_to_end_point_targets(
                start.map(v3),
                end.map(v3),
                *want_new,
                start_tan.map(v3),
                in_value(*start_type)?,
                end_tan.map(v3),
                in_value(*end_type)?,
            );
            if let Some(c) = st(o, r)? {
                o.push(b(c.is_some()));
                if let Some(c) = c {
                    o.extend([c.type_code() as f64, c.dim() as f64]);
                    put_nurb(o, &c);
                }
            }
        }
        OpIn::Trim { ivl, mode } => {
            let i = ivl_of(a, *ivl);
            let m = match mode {
                0 => TrimMode::Notify,
                1 => TrimMode::Silent,
                _ => TrimMode::IntervalOnly,
            };
            st(o, a.trim(&i, m))?;
        }
        OpIn::EditParam { ivl } => {
            let i = ivl_of(a, *ivl);
            st(o, a.edit_parameterization(&i))?;
        }
        OpIn::Eq { other } => {
            let eq = match other {
                Some(m) => a.approx_eq(&other_line(m)?),
                None => a.approx_eq(a),
            };
            o.extend([0.0, b(eq)]);
        }
        OpIn::Copy => {
            o.push(0.0);
            put_line(o, &a.copy());
        }
        OpIn::Analytic { ivl } => {
            let i = ivl_of(a, *ivl);
            if let Some(c) = st(o, a.create_analytic_curve(&i))? {
                o.push(b(c.is_some()));
                if let Some(c) = c {
                    put_line(o, &c);
                }
            }
        }
        OpIn::Assert { given, with_list } => {
            let k = Kernel::default();
            let mut list = AssertArray::new();
            let r = a.assert_valid(&k, with_list.then_some(&mut list), *given, ObjectKey(1));
            if let Some(ok) = st(o, r)? {
                o.extend([b(ok), list.len() as f64]);
                for r in list.reports() {
                    o.extend([r.test_index as f64, r.tol3d, r.value]);
                }
            }
        }
        OpIn::KindOf { t } => o.extend([0.0, b(a.is_kind_of(i64::from(*t)))]),
        OpIn::Canonical => {
            let c = a.canonical();
            let u = a.canonical_unit();
            o.push(0.0);
            put_vec(o, c.point);
            put_vec(o, c.vector);
            put_ivl(o, &c.domain);
            o.push(b(c.inside_out));
            put_vec(o, u.point);
            put_vec(o, u.vector);
            o.push(u.scale);
            put_ivl(o, &u.domain);
            o.push(b(u.inside_out));
        }
        OpIn::SetScale { s } => {
            a.set_line_scale(*s);
            o.push(0.0);
        }
        OpIn::SetDomain { a: x, b: y } => {
            a.set_analytic_domain(Extent1d::from_min_max(*x, *y));
            o.push(0.0);
        }
    }
    Ok(())
}

fn put_boxes(o: &mut Vec<f64>, boxes: &BoundingBoxes) {
    if let Some(nb) = &boxes.normal {
        put_vec(o, nb.min());
        put_vec(o, nb.max());
    }
    if let Some(pb) = &boxes.pseudo {
        for v in pb.basis() {
            put_vec(o, *v);
        }
        for e in pb.intervals() {
            put_ivl(o, e);
        }
    }
    if let Some(xb) = &boxes.polar {
        o.push(f64::from(xb.state().code()));
        for v in xb.basis() {
            put_vec(o, *v);
        }
        let d = xb.domain();
        o.extend([d.min().x, d.min().y, d.max().x, d.max().y]);
    }
}

/// The op's code in the record (`1` = `state` .. `40` = `set_domain`, as upstream's
/// test program numbers them).
fn op_code(op: &OpIn) -> f64 {
    match op {
        OpIn::State => 1.0,
        OpIn::Evaluate { .. } => 2.0,
        OpIn::EvaluateStep { .. } => 3.0,
        OpIn::EvaluatePoint { .. } => 4.0,
        OpIn::ToStep { .. } => 5.0,
        OpIn::ToNurbs { .. } => 6.0,
        OpIn::IsLine => 7.0,
        OpIn::Queries => 8.0,
        OpIn::IsDegenerate { .. } => 9.0,
        OpIn::DomainBoundary { .. } => 10.0,
        OpIn::ApproxLength { .. } => 11.0,
        OpIn::Length { .. } => 12.0,
        OpIn::Ends => 13.0,
        OpIn::BBox { .. } => 14.0,
        OpIn::TightBBox { .. } => 15.0,
        OpIn::Tessellate { .. } => 16.0,
        OpIn::Drop { .. } => 17.0,
        OpIn::Gps { .. } => 18.0,
        OpIn::StepInversion { .. } => 19.0,
        OpIn::IntersectLine { .. } => 20.0,
        OpIn::IntersectEllipse { .. } => 21.0,
        OpIn::Join { .. } => 22.0,
        OpIn::Adjust { .. } => 23.0,
        OpIn::To2d => 24.0,
        OpIn::To3d => 25.0,
        OpIn::Offset { .. } => 26.0,
        OpIn::Refresh => 27.0,
        OpIn::Reverse { .. } => 28.0,
        OpIn::Transform { .. } => 29.0,
        OpIn::Deform { .. } => 30.0,
        OpIn::Trim { .. } => 31.0,
        OpIn::EditParam { .. } => 32.0,
        OpIn::Eq { .. } => 33.0,
        OpIn::Copy => 34.0,
        OpIn::Analytic { .. } => 35.0,
        OpIn::Assert { .. } => 36.0,
        OpIn::KindOf { .. } => 37.0,
        OpIn::Canonical => 38.0,
        OpIn::SetScale { .. } => 39.0,
        OpIn::SetDomain { .. } => 40.0,
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut o = Vec::new();
    let made = match rust_make(&i.make) {
        Ok(m) => m,
        Err(Fail::Deferred(d)) => return Ok(*d),
        Err(Fail::Harness(e)) => return Err(e),
    };
    let mut a = match made {
        Ok(l) => {
            o.push(0.0);
            l
        }
        Err(s) => {
            o.push(s);
            return Ok(to_output(o));
        }
    };
    for op in &i.ops {
        o.push(op_code(op));
        match rust_op(op, &mut a, &mut o) {
            Ok(()) => {}
            Err(Fail::Deferred(d)) => return Ok(*d),
            Err(Fail::Harness(e)) => return Err(e),
        }
    }
    put_line(&mut o, &a);
    Ok(to_output(o))
}

// ---- generated cases --------------------------------------------------------------

fn small(rng: &mut Rng) -> f64 {
    // coordinates on a coarse grid sometimes, so coincidences happen
    if rng.chance(0.3) {
        rng.range_i64(-4, 4) as f64
    } else {
        rng.uniform(-10.0, 10.0)
    }
}

fn pt(rng: &mut Rng) -> [f64; 3] {
    [small(rng), small(rng), small(rng)]
}

fn dir(rng: &mut Rng) -> [f64; 3] {
    match rng.below(10) {
        0 => [0.0, 0.0, 0.0],
        1 => [1.0, 0.0, 0.0],
        2 => [0.0, 0.0, 1.0],
        _ => pt(rng),
    }
}

fn gen_bspline(rng: &mut Rng, a: [f64; 3], c: [f64; 3]) -> BSplineIn {
    // a degree-1 (sometimes degree-2) B-spline from a to c, or a wavy cubic
    match rng.below(3) {
        0 => BSplineIn {
            dim: 3,
            p: 1,
            cpts: vec![
                [Some(a[0]), Some(a[1]), Some(a[2]), None],
                [Some(c[0]), Some(c[1]), Some(c[2]), None],
            ],
            knots: vec![0.0, 0.0, 1.0, 1.0],
        },
        1 => {
            let m = [(a[0] + c[0]) / 2.0, (a[1] + c[1]) / 2.0, (a[2] + c[2]) / 2.0];
            BSplineIn {
                dim: 3,
                p: 2,
                cpts: vec![
                    [Some(a[0]), Some(a[1]), Some(a[2]), None],
                    [Some(m[0]), Some(m[1]), Some(m[2]), None],
                    [Some(c[0]), Some(c[1]), Some(c[2]), None],
                ],
                knots: vec![0.0, 0.0, 0.0, 2.0, 2.0, 2.0],
            }
        }
        _ => {
            let q = pt(rng);
            BSplineIn {
                dim: 3,
                p: 2,
                cpts: vec![
                    [Some(a[0]), Some(a[1]), Some(a[2]), None],
                    [Some(q[0]), Some(q[1]), Some(q[2]), None],
                    [Some(c[0]), Some(c[1]), Some(c[2]), None],
                ],
                knots: vec![1.0, 1.0, 1.0, 3.0, 3.0, 3.0],
            }
        }
    }
}

fn gen_domain(rng: &mut Rng) -> [f64; 2] {
    match rng.below(6) {
        0 => [0.0, 1.0],
        1 => [2.0, 7.0],
        2 => [-3.0, 3.0],
        3 => [1.0, 1.0],
        _ => {
            let x = rng.uniform(-5.0, 5.0);
            [x, x + rng.uniform(0.0, 8.0)]
        }
    }
}

fn gen_db(rng: &mut Rng) -> (LineDbIn, u32) {
    let a = pt(rng);
    let c = pt(rng);
    let dim2 = rng.chance(0.25);
    let rat = rng.chance(0.2);
    let mut vals = Vec::new();
    for p in [a, c] {
        let w = if rat { rng.uniform(0.5, 2.0) } else { 1.0 };
        vals.extend([p[0] * if rat { w } else { 1.0 }, p[1] * if rat { w } else { 1.0 }]);
        if !dim2 {
            vals.push(p[2] * if rat { w } else { 1.0 });
        }
        if rat {
            vals.push(w);
        }
    }
    let d = gen_domain(rng);
    vals.extend([d[0], d[0], d[1], d[1]]);
    let v = dir(rng);
    let version = if rng.chance(0.5) { 30 } else { 33 };
    (
        LineDbIn {
            point: a,
            vector: v,
            domain: if rng.chance(0.1) { [d[1], d[0] - 1.0] } else { d },
            scale: rng.uniform(0.1, 4.0),
            inside_out: i32::from(rng.chance(0.3)),
            base: BaseDbIn {
                n: 1,
                p: 1,
                rat: i16::from(rat),
                dim: if dim2 { 2 } else { 3 },
                kt: rng.below(5),
                form: rng.below(7),
                vals,
            },
        },
        version,
    )
}

fn gen_make(rng: &mut Rng, depth: u32) -> MakeIn {
    let dim = if rng.chance(0.15) { 2 } else { 3 };
    // nested lines (other operands) use constructions that cannot fail
    match rng.below(if depth == 0 { 14 } else { 9 }) {
        0 => MakeIn::Default,
        1 | 2 => {
            let a = pt(rng);
            let c = if rng.chance(0.1) { a } else { pt(rng) };
            MakeIn::Points { a, b: c, dim }
        }
        3 | 4 => {
            let mut v = dir(rng);
            if v == [0.0, 0.0, 0.0] {
                v = [0.0, 1.0, 0.0];
            }
            MakeIn::Infinite {
                p: pt(rng),
                v,
                dim,
                inside_out: rng.chance(0.4),
            }
        }
        5..=8 => {
            let p = pt(rng);
            let v = dir(rng);
            let domain = gen_domain(rng);
            let scale = if rng.chance(0.2) { 1.0 } else { rng.uniform(0.1, 5.0) };
            let inside_out = rng.chance(0.4);
            let nurb = if rng.chance(0.25) {
                let e = pt(rng);
                Some(gen_bspline(rng, p, e))
            } else {
                None
            };
            MakeIn::Bounded {
                p,
                v,
                domain,
                scale,
                dim,
                inside_out,
                nurb,
            }
        }
        9 | 10 => {
            let a = pt(rng);
            let c = if rng.chance(0.1) { a } else { pt(rng) };
            MakeIn::Segment {
                dim,
                a,
                b: c,
                interval: if rng.chance(0.5) {
                    Some(gen_domain(rng))
                } else {
                    None
                },
            }
        }
        11 => {
            let mut v = dir(rng);
            if v == [0.0, 0.0, 0.0] {
                v = [1.0, 1.0, 0.0];
            }
            MakeIn::Canonical { p: pt(rng), v }
        }
        _ => {
            let (db, version) = gen_db(rng);
            MakeIn::Read {
                dim: if rng.chance(0.3) { 2 } else { 3 },
                version,
                binary: rng.chance(0.6),
                db,
            }
        }
    }
}

fn gen_ivl(rng: &mut Rng) -> IvlIn {
    match rng.below(5) {
        0 | 1 => NAT,
        2 => STEP,
        _ => {
            let a = rng.uniform(-4.0, 8.0);
            IvlIn::Explicit([a, a + rng.uniform(0.0, 6.0)])
        }
    }
}

fn gen_param(rng: &mut Rng) -> f64 {
    if rng.chance(0.3) {
        rng.range_i64(-2, 8) as f64
    } else {
        rng.uniform(-4.0, 9.0)
    }
}

#[allow(clippy::too_many_lines)]
fn gen_op(rng: &mut Rng) -> OpIn {
    match rng.below(40) {
        0 => OpIn::State,
        1 | 2 => OpIn::Evaluate {
            t: gen_param(rng),
            n: rng.below(4) as usize,
        },
        3 => OpIn::EvaluateStep {
            t: gen_param(rng),
            n: rng.below(4) as usize,
        },
        4 => OpIn::EvaluatePoint { t: gen_param(rng) },
        5 => OpIn::ToStep { t: gen_param(rng) },
        6 => OpIn::ToNurbs { t: gen_param(rng) },
        7 => OpIn::IsLine,
        8 => OpIn::Queries,
        9 => OpIn::IsDegenerate {
            tol: *rng.choose(&[0.0, 1e-6, 0.5, 3.0]).unwrap_or(&0.0),
            ivl: if rng.chance(0.5) { Some(gen_ivl(rng)) } else { None },
        },
        10 => {
            let u = rng.range_i64(-3, 3) as f64;
            let v = rng.range_i64(-3, 3) as f64;
            OpIn::DomainBoundary {
                dom: [u, v, u + rng.range_i64(0, 8) as f64, v + rng.range_i64(0, 8) as f64],
                tol: *rng.choose(&[1e-10, 1e-3, 0.5]).unwrap_or(&1e-10),
            }
        }
        11 => OpIn::ApproxLength {
            ivl: gen_ivl(rng),
            turn: rng.chance(0.5),
        },
        12 => OpIn::Length { ivl: gen_ivl(rng) },
        13 => OpIn::Ends,
        14 => OpIn::BBox {
            ivl: gen_ivl(rng),
            flags: 1 + rng.below(7) as u8,
        },
        15 => OpIn::TightBBox { ivl: gen_ivl(rng) },
        16 => OpIn::Tessellate {
            ivl: gen_ivl(rng),
            nseg: rng.below(6) as u32,
            flags: rng.below(8) as u8,
        },
        17 | 18 => OpIn::Drop {
            ivl: gen_ivl(rng),
            sop: *rng.choose(&[0u8, 3, 3, 4, 5]).unwrap_or(&3),
            p: pt(rng),
            tol: *rng.choose(&[1e-6, 0.5, 5.0, 20.0]).unwrap_or(&1e-6),
            target: if rng.chance(0.3) { Some(rng.uniform(0.0, 10.0)) } else { None },
        },
        19 | 20 => OpIn::Gps {
            ivl: gen_ivl(rng),
            sop: *rng.choose(&[0u8, 3, 4, 5]).unwrap_or(&3),
            p: pt(rng),
            tol: *rng.choose(&[1e-6, 0.5, 5.0, 20.0]).unwrap_or(&1e-6),
        },
        21 => OpIn::StepInversion { p: pt(rng) },
        22 | 23 => OpIn::IntersectLine {
            ivl: gen_ivl(rng),
            other: if rng.chance(0.1) {
                None
            } else {
                Some(Box::new(gen_make(rng, 1)))
            },
            other_ivl: gen_ivl(rng),
            tol: *rng.choose(&[1e-6, 1e-3, 0.5]).unwrap_or(&1e-6),
        },
        24 => {
            let a = pt(rng);
            OpIn::Join {
                end_this: rng.below(2) as u8,
                other_line: if rng.chance(0.6) {
                    Some(Box::new(gen_make(rng, 1)))
                } else {
                    None
                },
                other_bspline: None,
                end_other: rng.below(2) as u8,
                tol: if rng.chance(0.5) { Some(*rng.choose(&[1e-7, 1e-3, 1.0]).unwrap_or(&1e-7)) } else { None },
            }
            .with_bspline_fallback(rng, a)
        }
        25 => OpIn::Adjust { ivl: gen_ivl(rng) },
        26 => OpIn::To2d,
        27 => OpIn::To3d,
        28 => OpIn::Offset {
            n: dir(rng),
            d: rng.uniform(-3.0, 3.0),
        },
        29 => OpIn::Refresh,
        30 => OpIn::Reverse { ivl: gen_ivl(rng) },
        31 => {
            let x = dir(rng);
            let y = dir(rng);
            OpIn::Transform {
                frame: [pt(rng), x, y],
                scale: if rng.chance(0.4) {
                    Some([rng.uniform(0.2, 3.0), rng.uniform(0.2, 3.0), rng.uniform(0.2, 3.0)])
                } else {
                    None
                },
            }
        }
        32 => OpIn::Deform {
            start: if rng.chance(0.6) { Some(pt(rng)) } else { None },
            end: if rng.chance(0.6) { Some(pt(rng)) } else { None },
            want_new: rng.chance(0.7),
            start_tan: if rng.chance(0.5) { Some(dir(rng)) } else { None },
            start_type: if rng.chance(0.6) { 2 } else { rng.below(3) as u8 },
            end_tan: if rng.chance(0.5) { Some(dir(rng)) } else { None },
            end_type: if rng.chance(0.6) { 2 } else { rng.below(3) as u8 },
        },
        33 => OpIn::Trim {
            ivl: gen_ivl(rng),
            mode: rng.below(3) as u8,
        },
        34 => OpIn::EditParam { ivl: gen_ivl(rng) },
        35 => OpIn::Eq {
            other: if rng.chance(0.3) {
                None
            } else {
                Some(Box::new(gen_make(rng, 1)))
            },
        },
        36 => OpIn::Copy,
        37 => OpIn::Analytic { ivl: gen_ivl(rng) },
        38 => OpIn::KindOf {
            t: *rng
                .choose(&[14010u32, 14033, 14001, 14022, 1, 12000, 0])
                .unwrap_or(&14010),
        },
        _ => {
            match rng.below(4) {
                0 | 1 => OpIn::Canonical,
                2 => OpIn::SetScale {
                    s: rng.uniform(0.1, 3.0),
                },
                _ => {
                    let a = rng.uniform(-3.0, 3.0);
                    OpIn::SetDomain {
                        a,
                        b: a + rng.uniform(0.0, 4.0),
                    }
                }
            }
        }
    }
}

impl OpIn {
    /// A join without other line gets a B-spline from `a`.
    fn with_bspline_fallback(self, rng: &mut Rng, a: [f64; 3]) -> Self {
        match self {
            OpIn::Join {
                end_this,
                other_line: None,
                end_other,
                tol,
                ..
            } => {
                let c = pt(rng);
                OpIn::Join {
                    end_this,
                    other_line: None,
                    other_bspline: Some(gen_bspline(rng, a, c)),
                    end_other,
                    tol,
                }
            }
            other => other,
        }
    }
}

/// Whether `m` builds a line whose NURB has a non-empty knot interval and distinct
/// end points.
fn regular(m: &MakeIn) -> bool {
    let nonzero = |v: &[f64; 3]| v.iter().any(|&x| x != 0.0);
    match m {
        MakeIn::Points { a, b, .. } => a != b,
        MakeIn::Segment { a, b, interval, .. } => {
            a != b && interval.is_none_or(|[x, y]| (y - x).abs() > 1e-3)
        }
        MakeIn::Infinite { v, .. } | MakeIn::Canonical { v, .. } => nonzero(v),
        MakeIn::Bounded {
            v, domain, nurb, ..
        } => nonzero(v) && domain[1] > domain[0] + 1e-3 && nurb.is_none(),
        MakeIn::Default | MakeIn::Read { .. } => false,
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let make = gen_make(rng, 0);
    let n = 1 + rng.below(5) as usize;
    let mut ops: Vec<OpIn> = (0..n).map(|_| gen_op(rng)).collect();
    // `SmBSplineCurve::DeformToEndPointTargets` indexes past its arrays when the
    // degree elevation of a degenerate NURB fails: only the first
    // op on a regular line may deform into a new B-spline
    for (k, op) in ops.iter_mut().enumerate() {
        if let OpIn::Deform {
            start_type,
            end_type,
            ..
        } = op
        {
            if k > 0 || !regular(&make) {
                *start_type = 2;
                *end_type = 2;
            }
        }
    }
    if rng.chance(0.1) {
        ops.push(OpIn::Assert {
            given: true,
            with_list: rng.chance(0.7),
        });
    }
    Inputs { make, ops }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "curve.line"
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
