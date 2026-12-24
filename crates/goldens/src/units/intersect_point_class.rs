// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `intersect.point_class`: `SmPointClassification`, the
//! point-classification overloads of `SmTol` and the `SmSpaceBend` / `SmSpaceUnbend`
//! class type queries.
//!
//! Ported from upstream `source/SMLib/src/SmPointClass.cpp`; checked against its golden.
//! Rust: `solidcore::intersect::point_class`.
//!
//! A case is a script: a pool of `objects` (curves as in unit `curve.curve_p6`, planes,
//! points, a volume, region, edgeuse and "other" stand-in, and vertex, edge and face
//! objects), the source tolerances of two classifications `pc[0]`, `pc[1]`, and `ops`
//! on them. The Rust side produces a flat record (per op: code, status, outputs, state of
//! the target), reported as the `out` values. A Rust
//! error maps to its `SmStatus` (`-1` for one upstream cannot return); an `Unported`
//! error anywhere defers the case.
//!
//! The vertex, edge and face objects are B-rep records (see unit `intersect.curve_class_p1`,
//! [`BareTopology`]): their zone tolerances and the curve / surface of
//! `ComputePointParameters` come from the ported topology members.
//!
//! `MergeIntoObject` and `Combine` on a vertex run on the pool's B-rep
//! (`merge_into_brep`, `combine_in_brep`): the merge records its status, new-topology
//! counts and repointed classification, and combine writes the propagated surf/surf/surf
//! point to the vertex. A trace appended after the existing records reads every
//! pool vertex after each Combine: `op_index n_vertices (pool_index x y z)*`.
//!
//! Deferred cases: every op that reaches the other topology members (`SmVertex`, `SmEdge`,
//! `SmFace`, ...: `IsConnectedTo`, `GetBrep`, `GetPoint` / `SetPoint` of `FindObjPoint3d`,
//! `GetCurve`), the surface and volume point solves of
//! `ComputePointParameters` and `GetGap3d` (units `surface.surface_p4`,
//! `surface.volume_p2`), and stand-in regions and edgeuses whose
//! tolerance upstream takes from the system (the port asks their topology units).
//! Scripts never call a member of a stand-in object or of an `SmPoint3d` cast to
//! `SmObject` (undefined behaviour upstream): the Rust side rejects those ops, and the
//! generator redraws scripts the Rust side fails on and those outside the static input
//! contract ([`keeps_contract`]).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::curve::curve::p2::Curve;
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::{BoundedLineOptions, Line};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::solution_array::SolutionEnd;
use solidcore::geom::tol::zone_tol3d;
use solidcore::geom::vector3d::Vec3;
use solidcore::intersect::point_class::{
    space_bend_type, space_unbend_type, BrepMerge, ClassGeometry, ClassObject, ClassObjectKind,
    CombineBrep, PointClassType, PointClassification, Precedence, SPACE_BEND_TYPE_STRING,
    SPACE_UNBEND_TYPE_STRING,
};
use solidcore::kernel::Kernel;
use solidcore::math::Point2;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::surface::volume::Volume;
use solidcore::topology::{Brep, EdgeId};
use solidcore::{EntityRef, SolidError};

use super::intersect_curve_class_p1::BareTopology;
use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// The pool object kinds of a script record.
mod kind {
    pub const CURVE: usize = 0;
    pub const PLANE: usize = 1;
    pub const VOLUME: usize = 2;
    pub const POINT: usize = 3;
    pub const VERTEX: usize = 4;
    pub const EDGE: usize = 5;
    pub const FACE: usize = 6;
    pub const REGION: usize = 7;
    pub const EDGEUSE: usize = 8;
    pub const OTHER: usize = 9;
}

/// The op codes of a script record.
mod op {
    pub const RESET: usize = 0;
    pub const SET_CLASS_OBJECT: usize = 1;
    pub const SET_T: usize = 2;
    pub const SET_UV: usize = 3;
    pub const SET_UVW: usize = 4;
    pub const UNSET: usize = 5;
    pub const SET_GAP: usize = 6;
    pub const SET_PRESNAP: usize = 7;
    pub const SET_SSS: usize = 8;
    pub const SET_SRC_TOL: usize = 9;
    pub const SET_FACE: usize = 10;
    pub const ASSIGN: usize = 11;
    pub const COPY_CLASS_ONLY: usize = 12;
    pub const COPY_SSS: usize = 13;
    pub const COMBINE: usize = 14;
    pub const COMPUTE: usize = 15;
    pub const FIND: usize = 16;
    pub const GAP: usize = 17;
    pub const LOAD: usize = 18;
    pub const MERGE: usize = 19;
    pub const BREP: usize = 20;
    pub const CONNECTED: usize = 21;
    pub const CONNECTED_ANY: usize = 22;
    pub const CURVE_OBJECT: usize = 23;
    pub const OBJ_TOL: usize = 24;
    pub const XSECT_TOL: usize = 25;
    pub const SRC_TOL: usize = 26;
    pub const SET_DEVIATION: usize = 27;
    pub const BEND_TYPES: usize = 28;
}

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `intersect.point_class` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// `SM_USE_DEFAULT`.
const USE_DEFAULT: f64 = 9876543.21;
/// `SM_BIG_DOUBLE`.
const BIG: f64 = 1.0e20;

// ---- inputs -----------------------------------------------------------------------

#[derive(Debug, Clone)]
struct BSplineIn {
    dim: u64,
    oob: bool,
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for BSplineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineIn", 5)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "oob", "cpts", "p", "u"];
        let mut dim = None;
        let mut oob = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(BSplineIn {
            dim: ::serde::de::required(dim, "dim")?,
            oob: oob.unwrap_or_default(),
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "oob", "cpts", "p", "u"]))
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

/// A quadratic circular arc built by the Rust `CreateCircleSegment` (bit-identical to
/// upstream, see unit `nurbs.b_spline_curve_p1`) and handed to both sides as inline data.
#[derive(Debug, Clone)]
struct CircleIn {
    center: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    radius: f64,
    a0: f64,
    a1: f64,
}

impl ::serde::Serialize for CircleIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CircleIn", 6)?;
        __state.serialize_field("center", &self.center)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("a0", &self.a0)?;
        __state.serialize_field("a1", &self.a1)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CircleIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["center", "x", "y", "radius", "a0", "a1"];
        let mut center = None;
        let mut x = None;
        let mut y = None;
        let mut radius = None;
        let mut a0 = None;
        let mut a1 = None;
        for __entry in ::serde::de::fields(__content, "struct CircleIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "center" => ::serde::de::set(&mut center, "center", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "a0" => ::serde::de::set(&mut a0, "a0", __value)?,
                "a1" => ::serde::de::set(&mut a1, "a1", __value)?,
                _ => {}
            }
        }
        Ok(CircleIn {
            center: ::serde::de::required(center, "center")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            radius: ::serde::de::required(radius, "radius")?,
            a0: ::serde::de::required(a0, "a0")?,
            a1: ::serde::de::required(a1, "a1")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["center", "x", "y", "radius", "a0", "a1"]))
    }
}

#[derive(Debug, Clone)]
struct LineIn {
    p: [f64; 3],
    v: [f64; 3],
    domain: [f64; 2],
    scale: f64,
    inside_out: bool,
}

impl ::serde::Serialize for LineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("LineIn", 5)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("v", &self.v)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("scale", &self.scale)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for LineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["p", "v", "domain", "scale", "inside_out"];
        let mut p = None;
        let mut v = None;
        let mut domain = None;
        let mut scale = None;
        let mut inside_out = None;
        for __entry in ::serde::de::fields(__content, "struct LineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                _ => {}
            }
        }
        Ok(LineIn {
            p: ::serde::de::required(p, "p")?,
            v: ::serde::de::required(v, "v")?,
            domain: ::serde::de::required(domain, "domain")?,
            scale: scale.unwrap_or_else(one),
            inside_out: inside_out.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["p", "v", "domain", "scale", "inside_out"]))
    }
}

fn one() -> f64 {
    1.0
}

#[derive(Debug, Clone)]
enum CurveIn {
    Bspline(BSplineIn),
    Hermite(HermiteIn),
    Circle(CircleIn),
    Line(LineIn),
    /// A real `SmEllipse` / `SmCircle` (`ry = None`), angles in degrees.
    Conic(ConicIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Bspline(__field0) => __serializer.serialize_newtype_variant("CurveIn", 0, "bspline", __field0),
            CurveIn::Hermite(__field0) => __serializer.serialize_newtype_variant("CurveIn", 1, "hermite", __field0),
            CurveIn::Circle(__field0) => __serializer.serialize_newtype_variant("CurveIn", 2, "circle", __field0),
            CurveIn::Line(__field0) => __serializer.serialize_newtype_variant("CurveIn", 3, "line", __field0),
            CurveIn::Conic(__field0) => __serializer.serialize_newtype_variant("CurveIn", 4, "conic", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "hermite", "circle", "line", "conic"];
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
            "circle" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Circle(::serde::Deserialize::from_content(__content)?))
            }
            "line" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Line(::serde::Deserialize::from_content(__content)?))
            }
            "conic" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Conic(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An `SmEllipse(C, X, Y, [d0, d1], rx, ry, dim, ctx, NULL, io)` or, without `ry`, an
/// `SmCircle(C, X, Y, [d0, d1], rx, dim, ctx, NULL, io)`.
#[derive(Debug, Clone)]
struct ConicIn {
    center: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    domain: [f64; 2],
    rx: f64,
    ry: Option<f64>,
    inside_out: bool,
}

impl ::serde::Serialize for ConicIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ConicIn", 7)?;
        __state.serialize_field("center", &self.center)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("rx", &self.rx)?;
        __state.serialize_field("ry", &self.ry)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ConicIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["center", "x", "y", "domain", "rx", "ry", "inside_out"];
        let mut center = None;
        let mut x = None;
        let mut y = None;
        let mut domain = None;
        let mut rx = None;
        let mut ry = None;
        let mut inside_out = None;
        for __entry in ::serde::de::fields(__content, "struct ConicIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "center" => ::serde::de::set(&mut center, "center", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "rx" => ::serde::de::set(&mut rx, "rx", __value)?,
                "ry" => ::serde::de::set(&mut ry, "ry", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                _ => {}
            }
        }
        Ok(ConicIn {
            center: ::serde::de::required(center, "center")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            domain: ::serde::de::required(domain, "domain")?,
            rx: ::serde::de::required(rx, "rx")?,
            ry: ::serde::de::required(ry, "ry")?,
            inside_out: inside_out.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["center", "x", "y", "domain", "rx", "ry", "inside_out"]))
    }
}

#[derive(Debug, Clone)]
enum ObjIn {
    Curve(CurveIn),
    Plane { o: [f64; 3], n: [f64; 3] },
    Volume,
    Point([f64; 3]),
    Vertex,
    Edge(Option<usize>),
    Face(Option<usize>),
    Region,
    Edgeuse,
    Other,
}

impl ::serde::Serialize for ObjIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ObjIn::Curve(__field0) => __serializer.serialize_newtype_variant("ObjIn", 0, "curve", __field0),
            ObjIn::Plane { o, n } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("ObjIn", 1, "plane", 2)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            ObjIn::Volume => __serializer.serialize_unit_variant("ObjIn", 2, "volume"),
            ObjIn::Point(__field0) => __serializer.serialize_newtype_variant("ObjIn", 3, "point", __field0),
            ObjIn::Vertex => __serializer.serialize_unit_variant("ObjIn", 4, "vertex"),
            ObjIn::Edge(__field0) => __serializer.serialize_newtype_variant("ObjIn", 5, "edge", __field0),
            ObjIn::Face(__field0) => __serializer.serialize_newtype_variant("ObjIn", 6, "face", __field0),
            ObjIn::Region => __serializer.serialize_unit_variant("ObjIn", 7, "region"),
            ObjIn::Edgeuse => __serializer.serialize_unit_variant("ObjIn", 8, "edgeuse"),
            ObjIn::Other => __serializer.serialize_unit_variant("ObjIn", 9, "other"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ObjIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["curve", "plane", "volume", "point", "vertex", "edge", "face", "region", "edgeuse", "other"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "curve" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ObjIn::Curve(::serde::Deserialize::from_content(__content)?))
            }
            "plane" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["o", "n"];
                let mut o = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant ObjIn::Plane", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(ObjIn::Plane {
                    o: ::serde::de::required(o, "o")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "volume" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Volume)
            }
            "point" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ObjIn::Point(::serde::Deserialize::from_content(__content)?))
            }
            "vertex" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Vertex)
            }
            "edge" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ObjIn::Edge(::serde::Deserialize::from_content(__content)?))
            }
            "face" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ObjIn::Face(::serde::Deserialize::from_content(__content)?))
            }
            "region" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Region)
            }
            "edgeuse" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Edgeuse)
            }
            "other" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Other)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    Reset {
        t: usize,
        tol: Option<f64>,
    },
    SetClassObject {
        t: usize,
        class: i32,
        obj: Option<usize>,
    },
    SetT {
        t: usize,
        v: f64,
        snap: bool,
    },
    SetUv {
        t: usize,
        u: f64,
        v: f64,
    },
    SetUvw {
        t: usize,
        p: [f64; 3],
    },
    Unset {
        t: usize,
    },
    SetGap {
        t: usize,
        g: f64,
    },
    SetDeviation {
        t: usize,
        g: f64,
    },
    SetPresnap {
        t: usize,
        v: f64,
    },
    SetSss {
        t: usize,
        p: [f64; 3],
    },
    SetSrcTol {
        t: usize,
        tol: f64,
    },
    SetFace {
        t: usize,
        obj: Option<usize>,
    },
    Assign {
        t: usize,
    },
    CopyClassOnly {
        t: usize,
    },
    CopySss {
        t: usize,
    },
    Combine {
        t: usize,
    },
    Compute {
        t: usize,
        p: [f64; 3],
    },
    Find {
        t: usize,
    },
    Gap {
        t: usize,
        s: Option<usize>,
    },
    Load {
        t: usize,
        tol: f64,
        obj: usize,
        value: f64,
        /// Up to 10 solution parameters (missing ones are 0).
        params: Vec<f64>,
        offset: usize,
        pre: f64,
    },
    Merge {
        t: usize,
        p: [f64; 3],
    },
    Brep {
        t: usize,
    },
    Connected {
        t: usize,
        j: usize,
    },
    ConnectedAny {
        t: usize,
        js: Vec<usize>,
    },
    CurveObject {
        t: usize,
    },
    ObjTol {
        t: usize,
    },
    XsectTol {
        t: usize,
    },
    SrcTol {
        t: usize,
    },
    BendTypes {
        t: usize,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::Reset { t, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"reset")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::SetClassObject { t, class, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"set_class_object")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("class", class)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::SetT { t, v, snap } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"set_t")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("snap", snap)?;
                __state.end()
            }
            OpIn::SetUv { t, u, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"set_uv")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::SetUvw { t, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_uvw")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Unset { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"unset")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::SetGap { t, g } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_gap")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("g", g)?;
                __state.end()
            }
            OpIn::SetDeviation { t, g } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_deviation")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("g", g)?;
                __state.end()
            }
            OpIn::SetPresnap { t, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_presnap")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::SetSss { t, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_sss")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::SetSrcTol { t, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_src_tol")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::SetFace { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_face")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::Assign { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"assign")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::CopyClassOnly { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"copy_class_only")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::CopySss { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"copy_sss")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Combine { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"combine")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Compute { t, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"compute")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Find { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"find")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Gap { t, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"gap")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            OpIn::Load { t, tol, obj, value, params, offset, pre } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 8)?;
                __state.serialize_field("op", &"load")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("value", value)?;
                __state.serialize_field("params", params)?;
                __state.serialize_field("offset", offset)?;
                __state.serialize_field("pre", pre)?;
                __state.end()
            }
            OpIn::Merge { t, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"merge")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Brep { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"brep")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Connected { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"connected")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::ConnectedAny { t, js } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"connected_any")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("js", js)?;
                __state.end()
            }
            OpIn::CurveObject { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"curve_object")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::ObjTol { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"obj_tol")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::XsectTol { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"xsect_tol")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::SrcTol { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"src_tol")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::BendTypes { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"bend_types")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["reset", "set_class_object", "set_t", "set_uv", "set_uvw", "unset", "set_gap", "set_deviation", "set_presnap", "set_sss", "set_src_tol", "set_face", "assign", "copy_class_only", "copy_sss", "combine", "compute", "find", "gap", "load", "merge", "brep", "connected", "connected_any", "curve_object", "obj_tol", "xsect_tol", "src_tol", "bend_types"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "reset" => {
                const __FIELDS: &[&str] = &["t", "tol"];
                let mut t = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Reset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Reset {
                    t: ::serde::de::required(t, "t")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "set_class_object" => {
                const __FIELDS: &[&str] = &["t", "class", "obj"];
                let mut t = None;
                let mut class = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetClassObject", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetClassObject {
                    t: ::serde::de::required(t, "t")?,
                    class: ::serde::de::required(class, "class")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "set_t" => {
                const __FIELDS: &[&str] = &["t", "v", "snap"];
                let mut t = None;
                let mut v = None;
                let mut snap = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetT", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "snap" => ::serde::de::set(&mut snap, "snap", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetT {
                    t: ::serde::de::required(t, "t")?,
                    v: ::serde::de::required(v, "v")?,
                    snap: ::serde::de::required(snap, "snap")?,
                })
            }
            "set_uv" => {
                const __FIELDS: &[&str] = &["t", "u", "v"];
                let mut t = None;
                let mut u = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetUv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetUv {
                    t: ::serde::de::required(t, "t")?,
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "set_uvw" => {
                const __FIELDS: &[&str] = &["t", "p"];
                let mut t = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetUvw", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetUvw {
                    t: ::serde::de::required(t, "t")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "unset" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Unset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Unset {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "set_gap" => {
                const __FIELDS: &[&str] = &["t", "g"];
                let mut t = None;
                let mut g = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetGap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "g" => ::serde::de::set(&mut g, "g", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetGap {
                    t: ::serde::de::required(t, "t")?,
                    g: ::serde::de::required(g, "g")?,
                })
            }
            "set_deviation" => {
                const __FIELDS: &[&str] = &["t", "g"];
                let mut t = None;
                let mut g = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetDeviation", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "g" => ::serde::de::set(&mut g, "g", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetDeviation {
                    t: ::serde::de::required(t, "t")?,
                    g: ::serde::de::required(g, "g")?,
                })
            }
            "set_presnap" => {
                const __FIELDS: &[&str] = &["t", "v"];
                let mut t = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetPresnap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetPresnap {
                    t: ::serde::de::required(t, "t")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "set_sss" => {
                const __FIELDS: &[&str] = &["t", "p"];
                let mut t = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetSss", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetSss {
                    t: ::serde::de::required(t, "t")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "set_src_tol" => {
                const __FIELDS: &[&str] = &["t", "tol"];
                let mut t = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetSrcTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetSrcTol {
                    t: ::serde::de::required(t, "t")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "set_face" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetFace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetFace {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "assign" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Assign", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Assign {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "copy_class_only" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::CopyClassOnly", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::CopyClassOnly {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "copy_sss" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::CopySss", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::CopySss {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "combine" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Combine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Combine {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "compute" => {
                const __FIELDS: &[&str] = &["t", "p"];
                let mut t = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Compute", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Compute {
                    t: ::serde::de::required(t, "t")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "find" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Find", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Find {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "gap" => {
                const __FIELDS: &[&str] = &["t", "s"];
                let mut t = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Gap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Gap {
                    t: ::serde::de::required(t, "t")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "load" => {
                const __FIELDS: &[&str] = &["t", "tol", "obj", "value", "params", "offset", "pre"];
                let mut t = None;
                let mut tol = None;
                let mut obj = None;
                let mut value = None;
                let mut params = None;
                let mut offset = None;
                let mut pre = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Load", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "value" => ::serde::de::set(&mut value, "value", __value)?,
                        "params" => ::serde::de::set(&mut params, "params", __value)?,
                        "offset" => ::serde::de::set(&mut offset, "offset", __value)?,
                        "pre" => ::serde::de::set(&mut pre, "pre", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Load {
                    t: ::serde::de::required(t, "t")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    obj: ::serde::de::required(obj, "obj")?,
                    value: ::serde::de::required(value, "value")?,
                    params: ::serde::de::required(params, "params")?,
                    offset: ::serde::de::required(offset, "offset")?,
                    pre: ::serde::de::required(pre, "pre")?,
                })
            }
            "merge" => {
                const __FIELDS: &[&str] = &["t", "p"];
                let mut t = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Merge", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Merge {
                    t: ::serde::de::required(t, "t")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "brep" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Brep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Brep {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "connected" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Connected", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Connected {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "connected_any" => {
                const __FIELDS: &[&str] = &["t", "js"];
                let mut t = None;
                let mut js = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ConnectedAny", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "js" => ::serde::de::set(&mut js, "js", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ConnectedAny {
                    t: ::serde::de::required(t, "t")?,
                    js: ::serde::de::required(js, "js")?,
                })
            }
            "curve_object" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::CurveObject", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::CurveObject {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "obj_tol" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ObjTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ObjTol {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "xsect_tol" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::XsectTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::XsectTol {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "src_tol" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SrcTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SrcTol {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "bend_types" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::BendTypes", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::BendTypes {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Script {
    objects: Vec<ObjIn>,
    tol: [f64; 2],
    ops: Vec<OpIn>,
}

impl ::serde::Serialize for Script {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Script", 3)?;
        __state.serialize_field("objects", &self.objects)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Script {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["objects", "tol", "ops"];
        let mut objects = None;
        let mut tol = None;
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Script", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "objects" => ::serde::de::set(&mut objects, "objects", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Script {
            objects: ::serde::de::required(objects, "objects")?,
            tol: ::serde::de::required(tol, "tol")?,
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["objects", "tol", "ops"]))
    }
}

// ---- curves -----------------------------------------------------------------------

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

/// `c` with a circle replaced by its inline B-spline.
fn resolve(c: &CurveIn) -> Result<CurveIn, HarnessError> {
    let CurveIn::Circle(ci) = c else {
        return Ok(c.clone());
    };
    let frame = Axis2Placement::new(v3(ci.center), v3(ci.x), v3(ci.y));
    let arc = BSplineCurve::create_circle_segment(
        3,
        &frame,
        ci.radius,
        ci.a0,
        ci.a1,
        solidcore::nurbs::b_spline_curve::NurbCircleParam::Quadratic,
    )
    .map_err(|e| harness(format!("circle: {e}")))?;
    let cur = arc
        .gw_nurb()
        .ok_or_else(|| harness("circle without NURB"))?;
    Ok(CurveIn::Bspline(BSplineIn {
        dim: 3,
        oob: false,
        cpts: cur.cpts().iter().map(|p| [p.x, p.y, p.z, p.w]).collect(),
        p: cur.degree(),
        u: cur.knots().to_vec(),
    }))
}

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

fn build_line(l: &LineIn) -> Line {
    let opts = BoundedLineOptions {
        scale: l.scale,
        inside_out: l.inside_out,
        ..BoundedLineOptions::default()
    };
    Line::bounded(
        v3(l.p),
        v3(l.v),
        &Extent1d::from_min_max(l.domain[0], l.domain[1]),
        &opts,
    )
}

fn build_curve(c: &CurveIn) -> Result<Curve, HarnessError> {
    match &resolve(c)? {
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
        CurveIn::Line(l) => Ok(Curve::from(build_line(l))),
        CurveIn::Conic(c) => {
            let k = Kernel::default();
            let opts = EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: c.inside_out,
            };
            let domain = Extent1d::from_min_max(c.domain[0], c.domain[1]);
            let e = match c.ry {
                Some(ry) => {
                    Ellipse::new(&k, v3(c.center), v3(c.x), v3(c.y), domain, c.rx, ry, &opts)
                }
                None => {
                    Ellipse::new_circle(&k, v3(c.center), v3(c.x), v3(c.y), domain, c.rx, &opts)
                }
            }
            .map_err(|e| harness(format!("conic: {e}")))?;
            Ok(Curve::from(e))
        }
        CurveIn::Circle(_) => Err(harness("unresolved circle")),
    }
}

fn op_code(o: &OpIn) -> (usize, usize) {
    match *o {
        OpIn::Reset { t, .. } => (op::RESET, t),
        OpIn::SetClassObject { t, .. } => (op::SET_CLASS_OBJECT, t),
        OpIn::SetT { t, .. } => (op::SET_T, t),
        OpIn::SetUv { t, .. } => (op::SET_UV, t),
        OpIn::SetUvw { t, .. } => (op::SET_UVW, t),
        OpIn::Unset { t } => (op::UNSET, t),
        OpIn::SetGap { t, .. } => (op::SET_GAP, t),
        OpIn::SetDeviation { t, .. } => (op::SET_DEVIATION, t),
        OpIn::SetPresnap { t, .. } => (op::SET_PRESNAP, t),
        OpIn::SetSss { t, .. } => (op::SET_SSS, t),
        OpIn::SetSrcTol { t, .. } => (op::SET_SRC_TOL, t),
        OpIn::SetFace { t, .. } => (op::SET_FACE, t),
        OpIn::Assign { t } => (op::ASSIGN, t),
        OpIn::CopyClassOnly { t } => (op::COPY_CLASS_ONLY, t),
        OpIn::CopySss { t } => (op::COPY_SSS, t),
        OpIn::Combine { t } => (op::COMBINE, t),
        OpIn::Compute { t, .. } => (op::COMPUTE, t),
        OpIn::Find { t } => (op::FIND, t),
        OpIn::Gap { t, .. } => (op::GAP, t),
        OpIn::Load { t, .. } => (op::LOAD, t),
        OpIn::Merge { t, .. } => (op::MERGE, t),
        OpIn::Brep { t } => (op::BREP, t),
        OpIn::Connected { t, .. } => (op::CONNECTED, t),
        OpIn::ConnectedAny { t, .. } => (op::CONNECTED_ANY, t),
        OpIn::CurveObject { t } => (op::CURVE_OBJECT, t),
        OpIn::ObjTol { t } => (op::OBJ_TOL, t),
        OpIn::XsectTol { t } => (op::XSECT_TOL, t),
        OpIn::SrcTol { t } => (op::SRC_TOL, t),
        OpIn::BendTypes { t } => (op::BEND_TYPES, t),
    }
}

// ---- Rust side --------------------------------------------------------------------

/// A pool handle: index and kind.
#[derive(Debug, Clone, Copy, PartialEq)]
struct H(usize, ClassObjectKind);

impl ClassObject for H {
    fn class_kind(&self) -> ClassObjectKind {
        self.1
    }
}

enum PoolObj {
    Curve(Curve),
    Surface(Surface),
    Point(Vec3),
    Bare,
}

struct Pool {
    objs: Vec<PoolObj>,
    handles: Vec<H>,
    kinds: Vec<usize>,
    /// The vertex, edge and face objects as B-rep records ([`BareTopology`]).
    topo: BareTopology,
}

impl ClassGeometry<H> for Pool {
    fn curve(&self, o: H) -> Option<&Curve> {
        match self.objs.get(o.0) {
            Some(PoolObj::Curve(c)) => Some(c),
            _ => None,
        }
    }
    fn surface(&self, o: H) -> Option<&Surface> {
        match self.objs.get(o.0) {
            Some(PoolObj::Surface(s)) => Some(s),
            _ => None,
        }
    }
    fn volume(&self, _o: H) -> Option<&Volume> {
        None
    }
    fn point(&self, o: H) -> Option<Vec3> {
        match self.objs.get(o.0) {
            Some(PoolObj::Point(p)) => Some(*p),
            _ => None,
        }
    }
    fn classification_vertex_point(&self, o: H) -> Option<Vec3> {
        self.topo.vertex_point(o.0)
    }
    fn topology_zone_tol_3d(&self, o: H) -> Option<f64> {
        self.topo.zone_tol_3d(o.0).or_else(|| {
            if o.1 == ClassObjectKind::Edgeuse {
                Some(solidcore::geom::tol::ZONE_TOL_3D)
            } else {
                None
            }
        })
    }
    fn topology_entity(&self, o: H) -> Option<(&Brep, EntityRef)> {
        self.topo.entity(o.0)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<H> {
        self.handles.get(self.topo.index_of(e)?).copied()
    }
}

impl Pool {
    fn handle(&self, i: Option<usize>) -> Result<Option<H>, HarnessError> {
        i.map(|i| {
            self.handles
                .get(i)
                .copied()
                .ok_or_else(|| harness("object index out of range"))
        })
        .transpose()
    }

    fn kind(&self, o: Option<H>) -> Option<usize> {
        o.and_then(|h| self.kinds.get(h.0).copied())
    }

    /// Each B-rep entity's pool handle (the inverse of
    /// [`ClassGeometry::topology_entity`]).
    fn entity_handles(&self) -> Vec<(EntityRef, H)> {
        self.topo
            .ents
            .iter()
            .enumerate()
            .filter_map(|(i, e)| e.and_then(|e| self.handles.get(i).map(|h| (e, *h))))
            .collect()
    }

    /// The pool id of curve `c` (by address; an edge's curve is the pool curve the shim's
    /// edge shares), `-2` for one outside the pool.
    fn id_of_curve(&self, c: &Curve) -> f64 {
        self.objs
            .iter()
            .position(|o| matches!(o, PoolObj::Curve(x) if core::ptr::eq(x, c)))
            .or_else(|| self.topo.pool_curve_of(c))
            .map_or(-2.0, |i| i as f64)
    }
}

fn class_kind_of(k: usize) -> ClassObjectKind {
    match k {
        kind::CURVE => ClassObjectKind::Curve,
        kind::PLANE => ClassObjectKind::Surface,
        kind::VOLUME => ClassObjectKind::Volume,
        kind::POINT => ClassObjectKind::Point,
        kind::VERTEX => ClassObjectKind::Vertex,
        kind::EDGE => ClassObjectKind::Edge,
        kind::FACE => ClassObjectKind::Face,
        kind::REGION => ClassObjectKind::Region,
        kind::EDGEUSE => ClassObjectKind::Edgeuse,
        _ => ClassObjectKind::Other,
    }
}

fn build_pool(objects: &[ObjIn]) -> Result<Pool, HarnessError> {
    let mut pool = Pool {
        objs: Vec::new(),
        handles: Vec::new(),
        kinds: Vec::new(),
        topo: BareTopology::default(),
    };
    for (i, o) in objects.iter().enumerate() {
        // the curve of an edge object, the surface of a face object (earlier pool objects;
        // the shim rejects any other)
        let curve = match o {
            ObjIn::Edge(Some(c)) => match pool.objs.get(*c) {
                Some(PoolObj::Curve(x)) => Some((*c, x)),
                _ => None,
            },
            _ => None,
        };
        let surface = match o {
            ObjIn::Face(Some(sf)) => match pool.objs.get(*sf) {
                Some(PoolObj::Surface(x)) => Some(x),
                _ => None,
            },
            _ => None,
        };
        let (k, obj) = match o {
            ObjIn::Curve(c) => (kind::CURVE, PoolObj::Curve(build_curve(c)?)),
            ObjIn::Plane { o, n } => (
                kind::PLANE,
                PoolObj::Surface(Surface::from(Plane::from_normal(v3(*o), v3(*n)))),
            ),
            ObjIn::Volume => (kind::VOLUME, PoolObj::Bare),
            ObjIn::Point(p) => (kind::POINT, PoolObj::Point(v3(*p))),
            ObjIn::Vertex => (kind::VERTEX, PoolObj::Bare),
            ObjIn::Edge(_) => (kind::EDGE, PoolObj::Bare),
            ObjIn::Face(_) => (kind::FACE, PoolObj::Bare),
            ObjIn::Region => (kind::REGION, PoolObj::Bare),
            ObjIn::Edgeuse => (kind::EDGEUSE, PoolObj::Bare),
            ObjIn::Other => (kind::OTHER, PoolObj::Bare),
        };
        pool.topo.push(class_kind_of(k), curve, surface)?;
        pool.objs.push(obj);
        pool.handles.push(H(i, class_kind_of(k)));
        pool.kinds.push(k);
    }
    Ok(pool)
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// A Rust failure: deferred for `Unported`, a harness error otherwise.
enum Fail {
    Deferred(Box<Output>),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// `Ok(v)` or the status; `Unported` defers the case.
fn st<T>(r: solidcore::Result<T>) -> Result<Result<T, f64>, Fail> {
    match r {
        Ok(v) => Ok(Ok(v)),
        Err(e) => match Output::unported(&e) {
            Some(o) => Err(Fail::Deferred(Box::new(o))),
            None => Ok(Err(status(&e))),
        },
    }
}

fn put_state(o: &mut Vec<f64>, pc: &PointClassification<H>) {
    let id = |h: Option<H>| h.map_or(-1.0, |h| h.0 as f64);
    o.push(f64::from(pc.point_class().code()));
    o.push(id(pc.object()));
    o.push(id(pc.face()));
    o.push(pc.deviation());
    o.push(pc.t_param());
    let uv = pc.uv_param();
    o.extend([uv.x, uv.y]);
    let w = pc.uvw_param();
    o.extend([w.x, w.y, w.z]);
    o.push(b(pc.are_parameters_set()));
    o.push(pc.pre_snap_param());
    o.push(b(pc.sss_point_flag()));
    let s = pc.sss_point();
    o.extend([s.x, s.y, s.z]);
    o.push(pc.tolerance());
    o.push(id(pc.vertex_object()));
    o.push(id(pc.edge_object()));
    o.push(id(pc.face_object()));
}

fn rejected() -> Fail {
    Fail::Harness(harness("op rejected (undefined behaviour upstream)"))
}

fn is_stand_in(k: Option<usize>) -> bool {
    matches!(
        k,
        Some(kind::VOLUME | kind::REGION | kind::EDGEUSE | kind::OTHER)
    )
}

fn push_str(o: &mut Vec<f64>, s: &str) {
    o.push(s.len() as f64);
    o.extend(s.bytes().map(f64::from));
}

fn rust_run(s: &Script) -> Result<Vec<f64>, Fail> {
    let mut k = Kernel::default();
    let mut pool = build_pool(&s.objects)?;
    let mut pcs: [PointClassification<H>; 2] = [
        // SmPointClassification(SmZoneTol3d(tol)): the conversion happens once, in the
        // argument
        PointClassification::new(zone_tol3d(&k, s.tol[0])),
        PointClassification::new(zone_tol3d(&k, s.tol[1])),
    ];
    let mut o: Vec<f64> = Vec::new();
    let mut vertices = Vec::new();
    // after a deferred op the remaining ops still run (their state may differ from
    // upstream's) so that every op sees the run-time rejections of the shim
    let mut deferred: Option<Box<Output>> = None;
    for (op_index, x) in s.ops.iter().enumerate() {
        let mut step = || -> Result<(), Fail> {
            let (code, t) = op_code(x);
            if t > 1 {
                return Err(harness("bad target").into());
            }
            let other = pcs
                .get(1 - t)
                .copied()
                .ok_or_else(|| harness("bad target"))?;
            let pc = pcs.get_mut(t).ok_or_else(|| harness("bad target"))?;
            let ok = pool.kind(pc.object());
            let class = pc.point_class();
            o.push(code as f64);
            match x {
                OpIn::Reset { tol, .. } => {
                    pc.reset(&k, tol.map(|v| zone_tol3d(&k, v)));
                    o.push(0.0);
                }
                OpIn::SetClassObject { class, obj, .. } => {
                    let c =
                        PointClassType::from_code(*class).ok_or_else(|| harness("bad class"))?;
                    pc.set_class_object(c, pool.handle(*obj)?);
                    o.push(0.0);
                }
                OpIn::SetT { v, snap, .. } => {
                    pc.set_t_param(*v, *snap);
                    o.push(0.0);
                }
                OpIn::SetUv { u, v, .. } => {
                    pc.set_uv_param(Point2::new(*u, *v));
                    o.push(0.0);
                }
                OpIn::SetUvw { p, .. } => {
                    pc.set_uvw_param(v3(*p));
                    o.push(0.0);
                }
                OpIn::Unset { .. } => {
                    pc.unset_parameters();
                    o.push(0.0);
                }
                OpIn::SetGap { g, .. } => {
                    pc.set_gap_3d(*g);
                    o.push(0.0);
                }
                OpIn::SetDeviation { g, .. } => {
                    pc.set_deviation(*g);
                    o.push(0.0);
                }
                OpIn::SetPresnap { v, .. } => {
                    pc.set_pre_snap_param(*v);
                    o.push(0.0);
                }
                OpIn::SetSss { p, .. } => {
                    pc.set_sss_point(v3(*p));
                    o.push(0.0);
                }
                OpIn::SetSrcTol { tol, .. } => {
                    pc.set_src_zone_tol_3d(zone_tol3d(&k, *tol));
                    o.push(0.0);
                }
                OpIn::SetFace { obj, .. } => {
                    pc.set_face(pool.handle(*obj)?);
                    o.push(0.0);
                }
                OpIn::Assign { .. } => {
                    *pc = other;
                    o.push(0.0);
                }
                OpIn::CopyClassOnly { .. } => {
                    pc.copy_classification_only(&other);
                    o.push(0.0);
                }
                OpIn::CopySss { .. } => {
                    pc.copy_sss_point(&other);
                    o.push(0.0);
                }
                OpIn::Combine { .. } => {
                    if class == PointClassType::Vertex && ok != Some(kind::VERTEX) {
                        return Err(rejected());
                    }
                    // A vertex classification writes a propagated surf/surf/surf point
                    // to its vertex: run Combine on the pool's B-rep, as upstream does
                    // through the object pointer.
                    let object = pc.object();
                    let target = object.and_then(|h| pool.topo.ents.get(h.0).copied().flatten());
                    let combined = match (object, target) {
                        (Some(object), Some(t @ EntityRef::Vertex(_))) => {
                            let mapping = pool.entity_handles();
                            let handle = move |e: EntityRef| {
                                mapping
                                    .iter()
                                    .find(|(m, _)| *m == e)
                                    .map_or(object, |(_, h)| *h)
                            };
                            let key_of = |e: EntityRef| {
                                super::boolean_topology_intersector_p1::p9_entity_ref(e)
                            };
                            let mut records = solidcore::topology::topology::NotifyRecords::new();
                            let mut attributes =
                                solidcore::geom::attribute::AttributeStore::default();
                            let mut env = solidcore::topology::edge::NotifyEnv {
                                records: &mut records,
                                attributes: &mut attributes,
                                context: None,
                                key_of: &key_of,
                            };
                            pc.combine_in_brep(
                                &other,
                                CombineBrep {
                                    k: &k,
                                    brep: &mut pool.topo.brep,
                                    target: t,
                                    handle: &handle,
                                    notifications: &mut env,
                                },
                            )
                        }
                        _ => pc.combine(&other),
                    };
                    let which = st(combined)?.map_err(|_| harness("combine failed"))?;
                    o.push(0.0);
                    o.push(if which == Precedence::This { 0.0 } else { 1.0 });
                    vertices.push(op_index as f64);
                    put_vertices(&mut vertices, &pool)?;
                }
                OpIn::Compute { p, .. } => {
                    if ok == Some(kind::POINT)
                        || is_stand_in(ok)
                        || class == PointClassType::Edgeuse
                    {
                        return Err(rejected());
                    }
                    o.push(
                        st(pc.compute_point_parameters(&k, &pool, v3(*p)))?
                            .err()
                            .unwrap_or(0.0),
                    );
                }
                OpIn::Find { .. } => {
                    if matches!(class, PointClassType::Edgeuse | PointClassType::Volume) {
                        return Err(rejected());
                    }
                    match st(pc.find_obj_point_3d(&k, &pool))? {
                        Ok(p) => o.extend([0.0, p.x, p.y, p.z]),
                        Err(c) => o.push(c),
                    }
                }
                OpIn::Gap { s, .. } => {
                    if s.is_some()
                        && (ok == Some(kind::POINT)
                            || matches!(class, PointClassType::Edgeuse | PointClassType::Volume))
                    {
                        return Err(rejected());
                    }
                    let surf = match pool.handle(*s)? {
                        Some(h) => Some(
                            pool.surface(h)
                                .ok_or_else(|| harness("gap: not a surface"))?,
                        ),
                        None => None,
                    };
                    let g = st(pc.gap_3d(&k, &pool, surf))?.map_err(|_| harness("gap failed"))?;
                    o.extend([0.0, g]);
                }
                OpIn::Load {
                    tol,
                    obj,
                    value,
                    params,
                    offset,
                    pre,
                    ..
                } => {
                    let h = pool
                        .handle(Some(*obj))?
                        .ok_or_else(|| harness("load: no object"))?;
                    if pool.kinds.get(*obj) == Some(&kind::POINT) {
                        return Err(rejected());
                    }
                    let mut end = SolutionEnd::new();
                    end.solution_value = *value;
                    for (d, s) in end.parameters.iter_mut().zip(params) {
                        *d = *s;
                    }
                    let r = pc.load_from_intersection(zone_tol3d(&k, *tol), h, &end, *offset, *pre);
                    o.push(st(r)?.err().unwrap_or(0.0));
                }
                OpIn::Merge { p, .. } => {
                    if matches!(
                        ok,
                        Some(kind::POINT | kind::REGION | kind::FACE | kind::EDGE)
                    ) {
                        return Err(rejected());
                    }
                    // A vertex classification merges into the pool's real B-rep vertex:
                    // upstream mutates that vertex and repoints the classification, so
                    // run the merge on the arena the classification handles name. Other
                    // classification objects (stand-ins, curves, ...) have no entity
                    // here; the opaque path reports upstream's SM_ERR for them.
                    let object = pc.object();
                    let target = object.and_then(|h| pool.topo.ents.get(h.0).copied().flatten());
                    let merged = match (object, target) {
                        (Some(object), Some(t @ EntityRef::Vertex(_))) => {
                            // `ClassGeometry` cannot hand out the arena mutably: map the
                            // entity back to its pool handle here, where the B-rep is
                            // borrowed mutably and the handles are a local copy.
                            let mapping = pool.entity_handles();
                            let handle = move |e: EntityRef| {
                                mapping
                                    .iter()
                                    .find(|(m, _)| *m == e)
                                    .map_or(object, |(_, h)| *h)
                            };
                            let key_of = |e: EntityRef| {
                                super::boolean_topology_intersector_p1::p9_entity_ref(e)
                            };
                            let curve_ref =
                                |e: EdgeId, type_code: i64| solidcore::geom::object::ObjectRef {
                                    key: solidcore::geom::attribute::ObjectKey(
                                        ((type_code as u64) << 32) | u64::from(e.index()),
                                    ),
                                    type_code,
                                };
                            let mut records = solidcore::topology::topology::NotifyRecords::new();
                            let mut attributes =
                                solidcore::geom::attribute::AttributeStore::default();
                            let mut env = solidcore::topology::edge::NotifyEnv {
                                records: &mut records,
                                attributes: &mut attributes,
                                context: None,
                                key_of: &key_of,
                            };
                            pc.merge_into_brep(
                                &mut k,
                                v3(*p),
                                BrepMerge {
                                    brep: &mut pool.topo.brep,
                                    target: t,
                                    handle: &handle,
                                    notifications: &mut env,
                                    curve_ref: &curve_ref,
                                },
                            )
                        }
                        _ => pc.merge_into_object(&k, v3(*p)),
                    };
                    match st(merged)? {
                        Ok(m) => {
                            o.extend([0.0, m.new_edges.len() as f64, m.new_vertices.len() as f64]);
                        }
                        Err(c) => o.extend([c, 0.0, 0.0]),
                    }
                }
                OpIn::Brep { .. } => {
                    if class == PointClassType::Edgeuse {
                        return Err(rejected());
                    }
                    let r = st(pc.brep(&pool, None))?.map_err(|_| harness("brep failed"))?;
                    o.extend([0.0, b(r.is_some())]);
                }
                OpIn::Connected { j, .. } => {
                    let tgt = topo_target(&pool, *j)?;
                    if matches!(ok, Some(kind::POINT | kind::EDGEUSE)) {
                        return Err(rejected());
                    }
                    let r = st(pc.is_connected_to(&pool, tgt))?
                        .map_err(|_| harness("connected failed"))?;
                    o.extend([0.0, b(r)]);
                }
                OpIn::ConnectedAny { js, .. } => {
                    let tgts = js
                        .iter()
                        .map(|&j| topo_target(&pool, j))
                        .collect::<Result<Vec<_>, _>>()?;
                    if matches!(ok, Some(kind::POINT | kind::EDGEUSE)) {
                        return Err(rejected());
                    }
                    let r = st(pc.is_connected_to_any(&pool, &tgts))?
                        .map_err(|_| harness("connected failed"))?;
                    o.extend([0.0, b(r.is_some()), r.map_or(-1.0, |i| i as f64)]);
                }
                OpIn::CurveObject { .. } => {
                    if class == PointClassType::Edgeuse {
                        return Err(rejected());
                    }
                    let r =
                        st(pc.curve_object(&pool))?.map_err(|_| harness("curve object failed"))?;
                    o.extend([0.0, r.map_or(-1.0, |c| pool.id_of_curve(c))]);
                }
                OpIn::ObjTol { .. } | OpIn::XsectTol { .. } => {
                    if ok == Some(kind::POINT) {
                        return Err(rejected());
                    }
                    let r = if matches!(x, OpIn::ObjTol { .. }) {
                        pc.obj_zone_tol_3d(&k, &pool)
                    } else {
                        pc.xsect_tol_3d(&k, &pool)
                    };
                    let v = st(r)?.map_err(|_| harness("tolerance failed"))?;
                    o.extend([0.0, v]);
                }
                OpIn::SrcTol { .. } => o.extend([0.0, pc.src_zone_tol_3d()]),
                OpIn::BendTypes { .. } => {
                    o.push(0.0);
                    o.push(space_bend_type() as f64);
                    o.push(space_unbend_type() as f64);
                    push_str(&mut o, SPACE_BEND_TYPE_STRING);
                    push_str(&mut o, SPACE_UNBEND_TYPE_STRING);
                }
            }
            put_state(&mut o, pc);
            Ok(())
        };
        match step() {
            Ok(()) => {}
            Err(Fail::Deferred(d)) => {
                deferred.get_or_insert(d);
            }
            Err(e) => return Err(e),
        }
    }
    if let Some(d) = deferred {
        Err(Fail::Deferred(d))
    } else {
        o.extend(vertices);
        Ok(o)
    }
}

/// Read the arena, rather than the classification's copy of the SSS point.
fn put_vertices(out: &mut Vec<f64>, pool: &Pool) -> Result<(), HarnessError> {
    let vertices: Vec<_> = pool
        .topo
        .ents
        .iter()
        .enumerate()
        .filter_map(|(index, e)| {
            if let Some(EntityRef::Vertex(v)) = e {
                Some((index, *v))
            } else {
                None
            }
        })
        .collect();
    out.push(vertices.len() as f64);
    for (index, v) in vertices {
        let p = solidcore::topology::vertex::point(&pool.topo.brep, v)
            .map_err(|e| harness(e.to_string()))?;
        out.extend([index as f64, p.x, p.y, p.z]);
    }
    Ok(())
}

/// A topology target of `IsConnectedTo`.
fn topo_target(pool: &Pool, j: usize) -> Result<H, HarnessError> {
    match pool.kinds.get(j) {
        Some(&(kind::VERTEX | kind::EDGE | kind::FACE)) => pool
            .handles
            .get(j)
            .copied()
            .ok_or_else(|| harness("bad target")),
        _ => Err(harness("IsConnectedTo: target is not topology")),
    }
}

fn rust(s: &Script) -> Result<Output, HarnessError> {
    match rust_run(s) {
        Ok(v) => Ok(Output::new().values("out", v)),
        Err(Fail::Deferred(o)) => Ok(*o),
        Err(Fail::Harness(e)) => Err(e),
    }
}

// ---- generator --------------------------------------------------------------------

fn rp(rng: &mut Rng, s: f64) -> [f64; 3] {
    rng.point3(-s, s)
}

/// A random clamped B-spline (sometimes rational or 2D).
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
    let mut ks: Vec<f64> = (0..n - p)
        .map(|_| a + len * rng.uniform(0.05, 0.95))
        .collect();
    ks.sort_by(f64::total_cmp);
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
    BSplineIn {
        dim: if two_d { 2 } else { 3 },
        oob: rng.chance(0.1),
        cpts,
        p,
        u,
    }
}

fn gen_curve(rng: &mut Rng) -> CurveIn {
    match rng.below(10) {
        0..=1 => {
            // a0 + span stays within the [-360, 360] that CreateCircleSegment accepts
            let a0 = rng.uniform(-90.0, 0.0);
            let c = CurveIn::Circle(CircleIn {
                center: rp(rng, 5.0),
                x: [1.0, 0.0, 0.0],
                y: [0.0, rng.uniform(0.5, 1.0), rng.uniform(-0.5, 0.5)],
                radius: rng.uniform(0.5, 10.0),
                a0,
                a1: a0 + rng.uniform(20.0, 360.0),
            });
            resolve(&c).unwrap_or(c)
        }
        2..=3 => {
            let d0 = rng.uniform(-5.0, 5.0);
            CurveIn::Line(LineIn {
                p: rp(rng, 10.0),
                v: rp(rng, 3.0),
                domain: [d0, d0 + rng.uniform(0.5, 10.0)],
                scale: *rng.choose(&[1.0, 1.0, 2.0, 0.5]).unwrap_or(&1.0),
                inside_out: rng.chance(0.3),
            })
        }
        4..=5 => CurveIn::Bspline(gen_bspline(rng)),
        6..=7 => {
            let d0 = rng.uniform(-180.0, 180.0);
            let mut y = rp(rng, 1.0);
            if y.iter().map(|c| c * c).sum::<f64>() < 1e-2 {
                y = [0.0, 1.0, 0.0];
            }
            CurveIn::Conic(ConicIn {
                center: rp(rng, 5.0),
                x: [1.0, 0.0, 0.0],
                y,
                domain: [d0, d0 + rng.uniform(10.0, 360.0)],
                rx: rng.uniform(0.5, 10.0),
                ry: rng.chance(0.5).then(|| rng.uniform(0.5, 10.0)),
                inside_out: rng.chance(0.2),
            })
        }
        _ => CurveIn::Hermite(HermiteIn {
            dim: 3,
            p1: rp(rng, 5.0),
            d1: rp(rng, 5.0),
            p2: rp(rng, 5.0),
            d2: rp(rng, 5.0),
        }),
    }
}

fn gen_objects(rng: &mut Rng) -> Vec<ObjIn> {
    let mut objs = Vec::new();
    for _ in 0..=rng.below(3) {
        objs.push(ObjIn::Curve(gen_curve(rng)));
    }
    let mut n = rp(rng, 1.0);
    if n.iter().map(|c| c * c).sum::<f64>() < 1e-3 {
        n = [0.0, 0.0, 1.0];
    }
    objs.push(ObjIn::Plane { o: rp(rng, 5.0), n });
    objs.push(ObjIn::Point(rp(rng, 10.0)));
    objs.push(ObjIn::Point(rp(rng, 10.0)));
    objs.push(ObjIn::Vertex);
    objs.push(ObjIn::Vertex);
    objs.push(ObjIn::Edge(Some(0)));
    let plane = objs.iter().position(|o| matches!(o, ObjIn::Plane { .. }));
    objs.push(ObjIn::Face(plane));
    objs.push(ObjIn::Volume);
    objs.push(ObjIn::Region);
    objs.push(ObjIn::Edgeuse);
    objs.push(ObjIn::Other);
    objs
}

/// Pool indices of objects of kind `k`.
fn of_kind(objs: &[ObjIn], k: usize) -> Vec<usize> {
    objs.iter()
        .enumerate()
        .filter(|(_, o)| obj_kind(o) == k)
        .map(|(i, _)| i)
        .collect()
}

fn obj_kind(o: &ObjIn) -> usize {
    match o {
        ObjIn::Curve(_) => kind::CURVE,
        ObjIn::Plane { .. } => kind::PLANE,
        ObjIn::Volume => kind::VOLUME,
        ObjIn::Point(_) => kind::POINT,
        ObjIn::Vertex => kind::VERTEX,
        ObjIn::Edge(_) => kind::EDGE,
        ObjIn::Face(_) => kind::FACE,
        ObjIn::Region => kind::REGION,
        ObjIn::Edgeuse => kind::EDGEUSE,
        ObjIn::Other => kind::OTHER,
    }
}

fn class_object_kind(class: i32) -> Option<usize> {
    match class {
        101 => Some(kind::REGION),
        102 => Some(kind::FACE),
        103 => Some(kind::EDGE),
        104 => Some(kind::VERTEX),
        105 => Some(kind::POINT),
        106 => Some(kind::CURVE),
        107 => Some(kind::PLANE),
        108 => Some(kind::VOLUME),
        109 => Some(kind::EDGEUSE),
        _ => None,
    }
}

/// A point near the pool's first curve or plane, or anywhere.
fn gen_point(k: &Kernel, rng: &mut Rng, objs: &[ObjIn]) -> [f64; 3] {
    let near = |rng: &mut Rng, p: [f64; 3], d: f64| {
        let e = rp(rng, d);
        [p[0] + e[0], p[1] + e[1], p[2] + e[2]]
    };
    if rng.chance(0.7) {
        if let Some(ObjIn::Curve(c)) = objs.first() {
            if let Ok(curve) = build_curve(c) {
                let ivl = curve.natural_interval();
                let t = ivl.min() + (ivl.max() - ivl.min()) * rng.uniform(-0.1, 1.1);
                if let Ok(p) = curve.evaluate_point(k, t) {
                    let d = *rng
                        .choose(&[0.0, 1e-9, 1e-6, 1e-4, 0.1, 2.0])
                        .unwrap_or(&0.0);
                    return near(rng, [p.x, p.y, p.z], d);
                }
            }
        }
    }
    rp(rng, 20.0)
}

fn gen_class_object(rng: &mut Rng, objs: &[ObjIn], geometric: bool) -> (i32, Option<usize>) {
    let classes: &[i32] = if geometric {
        &[106, 106, 106, 107, 105, 108]
    } else {
        &[100, 101, 102, 103, 104, 105, 106, 107, 108, 109, 110]
    };
    let class = *rng.choose(classes).unwrap_or(&106);
    // SetClassObject(class, NULL) is valid for any class (the class becomes UNKNOWN)
    if rng.chance(0.1) {
        return (class, None);
    }
    let obj = class_object_kind(class).and_then(|k| {
        let ids = of_kind(objs, k);
        rng.choose(&ids).copied()
    });
    if class_object_kind(class).is_some() && obj.is_none() {
        return (100, None);
    }
    (class, obj)
}

fn gen_tol(rng: &mut Rng) -> f64 {
    *rng.choose(&[1e-5, 1e-5, 1e-3, 0.1, 2e-5, USE_DEFAULT, 0.0])
        .unwrap_or(&1e-5)
}

fn gen_op(k: &Kernel, rng: &mut Rng, objs: &[ObjIn], geometric: bool) -> OpIn {
    let t = rng.below(2) as usize;
    let topo: Vec<usize> = objs
        .iter()
        .enumerate()
        .filter(|(_, o)| matches!(o, ObjIn::Vertex | ObjIn::Edge(_) | ObjIn::Face(_)))
        .map(|(i, _)| i)
        .collect();
    let any_obj: Vec<usize> = objs
        .iter()
        .enumerate()
        .filter(|(_, o)| !matches!(o, ObjIn::Point(_)))
        .map(|(i, _)| i)
        .filter(|&i| {
            !geometric
                || matches!(
                    objs.get(i),
                    Some(ObjIn::Curve(_) | ObjIn::Plane { .. } | ObjIn::Volume)
                )
        })
        .collect();
    loop {
        let r = rng.below(31);
        let op = match r {
            0 => OpIn::Reset {
                t,
                tol: rng.chance(0.5).then(|| gen_tol(rng)),
            },
            1..=3 => {
                let (class, obj) = gen_class_object(rng, objs, geometric);
                OpIn::SetClassObject { t, class, obj }
            }
            4 => OpIn::SetT {
                t,
                v: rng.uniform(-5.0, 10.0),
                snap: rng.chance(0.5),
            },
            5 => OpIn::SetUv {
                t,
                u: rng.uniform(-5.0, 5.0),
                v: rng.uniform(-5.0, 5.0),
            },
            6 => OpIn::SetUvw { t, p: rp(rng, 2.0) },
            7 => OpIn::Unset { t },
            8 => OpIn::SetGap {
                t,
                g: *rng.choose(&[0.0, 1e-6, 0.5, 2.0]).unwrap_or(&0.0),
            },
            9 => OpIn::SetDeviation {
                t,
                g: rng.uniform(0.0, 1.0),
            },
            10 => OpIn::SetPresnap {
                t,
                v: if rng.chance(0.3) {
                    BIG
                } else {
                    rng.uniform(-3.0, 3.0)
                },
            },
            11 => OpIn::SetSss { t, p: rp(rng, 5.0) },
            12 => OpIn::SetSrcTol {
                t,
                tol: gen_tol(rng),
            },
            13 => {
                let faces = of_kind(objs, kind::FACE);
                OpIn::SetFace {
                    t,
                    obj: if rng.chance(0.3) {
                        None
                    } else {
                        rng.choose(&faces).copied()
                    },
                }
            }
            14 => OpIn::Assign { t },
            15 => OpIn::CopyClassOnly { t },
            16 => OpIn::CopySss { t },
            17..=19 => OpIn::Combine { t },
            20..=22 => OpIn::Compute {
                t,
                p: gen_point(k, rng, objs),
            },
            23 => OpIn::Find { t },
            24 => {
                let planes = of_kind(objs, kind::PLANE);
                OpIn::Gap {
                    t,
                    s: if rng.chance(0.8) {
                        None
                    } else {
                        rng.choose(&planes).copied()
                    },
                }
            }
            25 => {
                let Some(&obj) = rng.choose(&any_obj) else {
                    continue;
                };
                let params = (0..10).map(|_| rng.uniform(-2.0, 5.0)).collect();
                OpIn::Load {
                    t,
                    tol: gen_tol(rng),
                    obj,
                    value: rng.uniform(0.0, 0.5),
                    params,
                    offset: rng.below(10) as usize,
                    pre: if rng.chance(0.5) {
                        BIG
                    } else {
                        rng.uniform(0.0, 1.0)
                    },
                }
            }
            26 => OpIn::Merge {
                t,
                p: gen_point(k, rng, objs),
            },
            27 => OpIn::Brep { t },
            28 => {
                if rng.chance(0.5) {
                    let Some(&j) = rng.choose(&topo) else {
                        continue;
                    };
                    OpIn::Connected { t, j }
                } else {
                    let n = rng.below(4) as usize;
                    let js = (0..n).filter_map(|_| rng.choose(&topo).copied()).collect();
                    OpIn::ConnectedAny { t, js }
                }
            }
            29 => OpIn::CurveObject { t },
            _ => match rng.below(4) {
                0 => OpIn::ObjTol { t },
                1 => OpIn::XsectTol { t },
                2 => OpIn::SrcTol { t },
                _ => OpIn::BendTypes { t },
            },
        };
        return op;
    }
}

fn gen_script(k: &Kernel, rng: &mut Rng) -> Script {
    let objects = gen_objects(rng);
    // most scripts stay on curves, surfaces and volumes (comparable now); some
    // exercise topology (deferred on the Rust side)
    let geometric = rng.chance(0.8);
    let n_ops = 2 + rng.below(12) as usize;
    let mut ops = Vec::new();
    // start both classifications on an object most of the time
    for t in 0..2 {
        if rng.chance(0.8) {
            let (class, obj) = gen_class_object(rng, &objects, geometric);
            ops.push(OpIn::SetClassObject { t, class, obj });
        }
    }
    for _ in 0..n_ops {
        ops.push(gen_op(k, rng, &objects, geometric));
    }
    Script {
        objects,
        tol: [gen_tol(rng), gen_tol(rng)],
        ops,
    }
}

// ---- input contract ---------------------------------------------------------------------

/// The object kind a classification type (code) needs (`Ok(None)` for `UNKNOWN` and
/// `NOTHING`).
fn kind_of_class(class: i32) -> Result<Option<usize>, ()> {
    Ok(Some(match class {
        100 | 110 => return Ok(None),
        101 => kind::REGION,
        102 => kind::FACE,
        103 => kind::EDGE,
        104 => kind::VERTEX,
        105 => kind::POINT,
        106 => kind::CURVE,
        107 => kind::PLANE,
        108 => kind::VOLUME,
        109 => kind::EDGEUSE,
        _ => return Err(()),
    }))
}

/// Whether a script keeps the static input contract ported from the reference's wrapper:
/// edges on curves and faces on planes, class objects of their class's kind, `SetFace` of a
/// face, `GetGap3d` of a plane, `LoadFromIntersection` of an object (not a point) whose
/// parameters stay inside the 10 of an `SmSolutionEnd`, and connection targets that are
/// topology.
fn keeps_contract(s: &Script) -> bool {
    let kinds: Vec<usize> = s.objects.iter().map(obj_kind).collect();
    let kind = |j: usize| kinds.get(j).copied();
    let geometry_ok = s.objects.iter().enumerate().all(|(i, o)| match o {
        ObjIn::Edge(Some(c)) => *c < i && kind(*c) == Some(kind::CURVE),
        ObjIn::Face(Some(p)) => *p < i && kind(*p) == Some(kind::PLANE),
        _ => true,
    });
    let topo = |j: usize| matches!(kind(j), Some(kind::VERTEX | kind::EDGE | kind::FACE));
    geometry_ok
        && s.ops.iter().all(|x| match x {
            OpIn::SetClassObject { class, obj, .. } => {
                kind_of_class(*class).is_ok_and(|want| obj.is_none_or(|j| kind(j).is_some() && kind(j) == want))
            }
            OpIn::SetFace { obj, .. } => obj.is_none_or(|j| kind(j) == Some(kind::FACE)),
            OpIn::Gap { s: srf, .. } => srf.is_none_or(|j| kind(j) == Some(kind::PLANE)),
            OpIn::Load { obj, offset, .. } => {
                let read = match kind(*obj) {
                    Some(kind::CURVE | kind::EDGE) => 1,
                    Some(kind::PLANE | kind::FACE) => 2,
                    Some(kind::VOLUME) => 3,
                    _ => 0,
                };
                kind(*obj).is_some_and(|k| k != kind::POINT) && *offset <= 9 && offset + read <= 10
            }
            OpIn::Connected { j, .. } => topo(*j),
            OpIn::ConnectedAny { js, .. } => js.len() <= 16 && js.iter().all(|j| topo(*j)),
            _ => true,
        })
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "intersect.point_class"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let k = &Kernel::default();
        for _ in 0..64 {
            let s = gen_script(k, rng);
            if !keeps_contract(&s) {
                continue;
            }
            if let Err(Fail::Harness(_)) = rust_run(&s) {
                continue;
            }
            return serde_json::to_value(s).ok();
        }
        None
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn combine_observes_vertex_mutation_and_bystanders() {
        let script: Script = serde_json::from_value(serde_json::json!({
            "objects": ["vertex", "vertex", "vertex"], "tol": [1e-5, 1e-5],
            "ops": [
                {"op": "set_class_object", "t": 0, "class": 104, "obj": 0},
                {"op": "set_class_object", "t": 1, "class": 104, "obj": 1},
                {"op": "set_gap", "t": 0, "g": 0.1},
                {"op": "set_gap", "t": 1, "g": 0.2},
                {"op": "set_sss", "t": 1, "p": [2, -3, 5]},
                {"op": "combine", "t": 0}
            ]
        }))
        .unwrap();
        let actual = rust(&script).unwrap();
        let out = &actual.values["out"];
        let start = out.len() - 14;
        // the trace: Combine's SetPoint moved vertex 0, the bystanders stay
        assert_eq!(
            &out[start..],
            &[5., 3., 0., 2., -3., 5., 1., 0., 0., 0., 2., 0., 0., 0.]
        );
    }

    /// Most generated scripts are not deferred.
    #[test]
    fn generated_scripts_are_mostly_comparable() {
        let mut rng = Rng::new(11);
        let (mut total, mut deferred) = (0, 0);
        for _ in 0..500 {
            let Some(v) = Runner.generate(&mut rng) else {
                continue;
            };
            let s: Script = serde_json::from_value(v).unwrap();
            total += 1;
            if matches!(rust_run(&s), Err(Fail::Deferred(_))) {
                deferred += 1;
            }
        }
        assert!(total > 450, "{total}");
        assert!(deferred * 2 < total, "{deferred} of {total} deferred");
    }
}

#[cfg(test)]
mod dump {
    use super::*;

    /// Prints generated case `PC_CASE` as JSON (a debugging aid:
    /// `PC_CASE=6 cargo test -p goldens --lib dump_case -- --ignored --nocapture`).
    #[test]
    #[ignore = "debugging aid; needs PC_CASE"]
    fn dump_case() {
        let i: usize = std::env::var("PC_CASE").unwrap().parse().unwrap();
        let mut rng = Rng::new(CaseContext::seed_for("intersect.point_class", i));
        let v = Runner.generate(&mut rng).unwrap();
        println!("{}", serde_json::to_string(&v).unwrap());
    }
}
