// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `intersect.curve_class_p3`: the part-3 members of `SmCurveClassification`
//! (`FindInterval`, `FindPointClass`, `IsCoincident`, `InsertPointClass`, `RemovePointClass`,
//! `MergePointClass`, `CleanupAndValidate`) and the static `sm_ChangeEdgePointClassToNearVertex`
//! and `sm_FixProblemsBySqueezing` of `SmCurveClass.cpp`.
//!
//! Ported from upstream `source/SMLib/src/SmCurveClass.cpp`; checked against its golden.
//! Rust: `solidcore::intersect::curve_class::p3`.
//!
//! A case is a script: a pool of `objects` (curves as in unit `curve.curve_p6` plus real
//! `SmEllipse` / `SmCircle`, planes, B-spline surfaces, points, vertex, edge and face objects,
//! loop and "other" stand-ins) and `ops` on two default classifications `cc[0]`, `cc[1]`: the
//! setters of unit `intersect.curve_class_p1` build them (intervals, boundary classifications,
//! the classification curve and tolerances), then the part-3 ops run. The Rust side produces a
//! flat record (per op: code, status, outputs, state of the classification(s)), reported as
//! the `out` values. A Rust error maps to its `SmStatus`
//! (`InvalidInput` 1007, `-1` for one upstream cannot return); an `Unported` error anywhere
//! defers the case.
//!
//! A third of the generated scripts, and the `face_*` fixtures, add a real one-face B-rep
//! (`face`, as in unit `intersect.curve_class_p4`: `heal_face_props::rust_brep` plus its down
//! face use's side) whose face, loops,
//! edges, vertices and edge uses follow the objects in the pool; their classifications then
//! name only its real topology (often along one of its edges), so the `SmEdge` / `SmVertex`
//! members (`GetVertex`, `GetInterval`, `GetCurve`, `GetPoint`, the zone tolerances) run the
//! ported topology through the `ClassGeometry::topology_entity` hook, and the topology walks of
//! `InsertPointClass`, `sm_ChangeEdgePointClassToNearVertex` and `CleanupAndValidate` run.
//!
//! In the other scripts the vertex, edge and face stand-ins are B-rep records in their bare
//! state (see unit `intersect.curve_class_p1`, [`BareTopology`]), so their zone tolerances are
//! recorded too.
//!
//! `InsertPointClass` runs through `insert_point_class_mut` on the pool's B-reps (the
//! `Combine` of a boundary merge moves a vertex to a surf/surf/surf point,
//! `SmVertex::SetPoint`), and the record then holds every vertex object's point.
//!
//! Deferred cases: the zone tolerance of an edge, vertex or face classification on a bare
//! stand-in next to a real B-rep (`topology.edge`, `topology.vertex`, `topology.face_p2`),
//! `MergeIntoObject` and the 2D tolerance mapping that needs a surface point solve.
//!
//! Generated scripts keep the input contract upstream defines: before each op its
//! preconditions are checked on the classifications the ops before it left
//! ([`undefined_upstream`]: indices within the intervals, `FindInterval` defined, no point
//! object where a zone tolerance is taken, no topology walk of a stand-in edge, ...), and
//! the generator redraws a script with an op outside them.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::{json, Value};

use solidcore::curve::curve::p2::Curve;
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::{BoundedLineOptions, Line};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tol::{eff_zero_param, zone_tol3d};
use solidcore::geom::vector3d::Vec3;
use solidcore::intersect::curve_class::p3::NO_INTERVAL;
use solidcore::intersect::curve_class::{
    self as cc_mod, change_edge_point_class_to_near_vertex, fix_problems_by_squeezing,
    CurveClassification, CurveInterval, IntervalPosition,
};
use solidcore::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::nurbs::srf_basic::Surface as NurbSurface;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::surface::volume::Volume;
use solidcore::{EntityRef, SolidError};
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::object::ObjectRef;
use solidcore::intersect::curve_class::p5::ClassGeometryMut;
use solidcore::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use solidcore::topology::edge::NotifyEnv;
use solidcore::topology::{Brep, EdgeId};

use super::intersect_curve_class_p1::{BareTopology, PoolTopology};
use super::intersect_curve_class_p4::{face_keeps_contract, face_brep, gen_face, topology_entities, topology_kinds};
use crate::units::heal_face_props::{self as hfp, FaceIn, LoopsIn};

use crate::case::{CaseContext, CaseSource};
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// The pool object kinds of a script record.
mod kind {
    pub const CURVE: usize = 0;
    pub const PLANE: usize = 1;
    pub const BSURF: usize = 2;
    pub const POINT: usize = 3;
    pub const VERTEX: usize = 4;
    pub const EDGE: usize = 5;
    pub const FACE: usize = 6;
    pub const LOOP: usize = 7;
    pub const OTHER: usize = 8;
}

/// The op codes of a script record.
mod op {
    pub const SET_SIZE: usize = 0;
    pub const REMOVE_AT: usize = 1;
    pub const IVL_SET: usize = 2;
    pub const IVL_SET_MIN: usize = 3;
    pub const IVL_SET_MAX: usize = 4;
    pub const IVL_RESET: usize = 5;
    pub const IVL_ASSIGN: usize = 6;
    pub const IVL_NEW: usize = 7;
    pub const PC_SET_CLASS: usize = 8;
    pub const PC_SET_T: usize = 9;
    pub const PC_SET_UV: usize = 10;
    pub const PC_SET_GAP: usize = 11;
    pub const PC_SET_SSS: usize = 12;
    pub const PC_SET_PRESNAP: usize = 13;
    pub const PC_SET_SRC_TOL: usize = 14;
    pub const SET_CURVE: usize = 15;
    pub const SET_SURFACE1: usize = 16;
    pub const SET_SURFACE2: usize = 17;
    pub const SET_FACE: usize = 18;
    pub const SET_INTERSECT_DATA: usize = 19;
    pub const SET_IS_CURVE_CURRENT: usize = 20;
    pub const SET_IGNORE_TANGENCY: usize = 21;
    pub const SET_IS_CURVE_OWNED: usize = 22;
    pub const SET_OK_TO_SET_TOL: usize = 23;
    pub const SET_FILLET_DATA: usize = 24;
    pub const SET_TGT_LOOPS_ONLY: usize = 25;
    pub const ADD_TGT_LOOP: usize = 26;
    pub const SET_SRC_TOL: usize = 27;
    pub const SET_UV_CURVE1: usize = 28;
    pub const SET_UV_CURVE2: usize = 29;
    pub const FIND_INTERVAL: usize = 30;
    pub const FIND_PC: usize = 31;
    pub const IS_COINCIDENT: usize = 32;
    pub const INSERT: usize = 33;
    pub const REMOVE_PC: usize = 34;
    pub const MERGE: usize = 35;
    pub const CLEANUP: usize = 36;
    pub const NEAR_VERTEX: usize = 37;
    pub const SQUEEZE: usize = 38;
}

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `intersect.curve_class_p3` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// `SM_USE_DEFAULT`.
const USE_DEFAULT: f64 = 9876543.21;
/// `SM_BIG_DOUBLE`.
const BIG: f64 = 1.0e20;

// ---- inputs -----------------------------------------------------------------------------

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
enum CurveIn {
    Bspline(BSplineIn),
    Hermite(HermiteIn),
    Line(LineIn),
    Conic(ConicIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Bspline(__field0) => __serializer.serialize_newtype_variant("CurveIn", 0, "bspline", __field0),
            CurveIn::Hermite(__field0) => __serializer.serialize_newtype_variant("CurveIn", 1, "hermite", __field0),
            CurveIn::Line(__field0) => __serializer.serialize_newtype_variant("CurveIn", 2, "line", __field0),
            CurveIn::Conic(__field0) => __serializer.serialize_newtype_variant("CurveIn", 3, "conic", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "hermite", "line", "conic"];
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

/// A B-spline surface: control net `net[i][j]` (`x y z w`, `w = NOW` non-rational).
#[derive(Debug, Clone)]
struct SurfIn {
    oob: bool,
    net: Vec<Vec<[f64; 4]>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl ::serde::Serialize for SurfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SurfIn", 6)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SurfIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["oob", "net", "p", "q", "u", "v"];
        let mut oob = None;
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct SurfIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                _ => {}
            }
        }
        Ok(SurfIn {
            oob: oob.unwrap_or_default(),
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["oob", "net", "p", "q", "u", "v"]))
    }
}

#[derive(Debug, Clone)]
enum ObjIn {
    Curve(CurveIn),
    Plane { o: [f64; 3], n: [f64; 3] },
    Bsurf(SurfIn),
    Point([f64; 3]),
    Vertex,
    Edge(Option<usize>),
    Face(Option<usize>),
    Loop,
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
            ObjIn::Bsurf(__field0) => __serializer.serialize_newtype_variant("ObjIn", 2, "bsurf", __field0),
            ObjIn::Point(__field0) => __serializer.serialize_newtype_variant("ObjIn", 3, "point", __field0),
            ObjIn::Vertex => __serializer.serialize_unit_variant("ObjIn", 4, "vertex"),
            ObjIn::Edge(__field0) => __serializer.serialize_newtype_variant("ObjIn", 5, "edge", __field0),
            ObjIn::Face(__field0) => __serializer.serialize_newtype_variant("ObjIn", 6, "face", __field0),
            ObjIn::Loop => __serializer.serialize_unit_variant("ObjIn", 7, "loop"),
            ObjIn::Other => __serializer.serialize_unit_variant("ObjIn", 8, "other"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ObjIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["curve", "plane", "bsurf", "point", "vertex", "edge", "face", "loop", "other"];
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
            "bsurf" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ObjIn::Bsurf(::serde::Deserialize::from_content(__content)?))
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
            "loop" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ObjIn::Loop)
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

/// A point classification: `class obj t gap presnap src_tol [sss]`.
#[derive(Debug, Clone, Copy)]
struct PcIn {
    class: i32,
    obj: Option<usize>,
    t: f64,
    gap: f64,
    presnap: f64,
    tol: f64,
    sss: Option<[f64; 3]>,
}

impl ::serde::Serialize for PcIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PcIn", 7)?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("obj", &self.obj)?;
        __state.serialize_field("t", &self.t)?;
        __state.serialize_field("gap", &self.gap)?;
        __state.serialize_field("presnap", &self.presnap)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("sss", &self.sss)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PcIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["class", "obj", "t", "gap", "presnap", "tol", "sss"];
        let mut class = None;
        let mut obj = None;
        let mut t = None;
        let mut gap = None;
        let mut presnap = None;
        let mut tol = None;
        let mut sss = None;
        for __entry in ::serde::de::fields(__content, "struct PcIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                "t" => ::serde::de::set(&mut t, "t", __value)?,
                "gap" => ::serde::de::set(&mut gap, "gap", __value)?,
                "presnap" => ::serde::de::set(&mut presnap, "presnap", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "sss" => ::serde::de::set(&mut sss, "sss", __value)?,
                _ => {}
            }
        }
        Ok(PcIn {
            class: ::serde::de::required(class, "class")?,
            obj: ::serde::de::required(obj, "obj")?,
            t: ::serde::de::required(t, "t")?,
            gap: ::serde::de::required(gap, "gap")?,
            presnap: ::serde::de::required(presnap, "presnap")?,
            tol: ::serde::de::required(tol, "tol")?,
            sss: ::serde::de::required(sss, "sss")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["class", "obj", "t", "gap", "presnap", "tol", "sss"]))
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    SetSize { t: usize, n: usize },
    RemoveAt { t: usize, j: usize },
    IvlSet { t: usize, j: usize, a: f64, b: f64 },
    IvlSetMin { t: usize, j: usize, v: f64 },
    IvlSetMax { t: usize, j: usize, v: f64 },
    IvlReset { t: usize, j: usize },
    IvlAssign { t: usize, j: usize, k: usize },
    IvlNew { t: usize, j: usize, with: bool, owner: bool, a: f64, b: f64 },
    PcSetClass { t: usize, j: usize, w: usize, class: i32, obj: Option<usize> },
    PcSetT { t: usize, j: usize, w: usize, v: f64 },
    PcSetUv { t: usize, j: usize, w: usize, u: f64, v: f64 },
    PcSetGap { t: usize, j: usize, w: usize, g: f64 },
    PcSetSss { t: usize, j: usize, w: usize, p: [f64; 3] },
    PcSetPresnap { t: usize, j: usize, w: usize, v: f64 },
    PcSetSrcTol { t: usize, j: usize, w: usize, tol: f64 },
    SetCurve { t: usize, obj: Option<usize>, owned: bool },
    SetSurface1 { t: usize, obj: Option<usize> },
    SetSurface2 { t: usize, obj: Option<usize> },
    SetFace { t: usize, obj: Option<usize> },
    SetIntersectData {
        t: usize,
        s1: Option<usize>,
        s2: Option<usize>,
        uv2: Option<usize>,
        current: bool,
        ti: Option<usize>,
    },
    SetIsCurveCurrent { t: usize, b: bool },
    SetIgnoreTangency { t: usize, b: bool },
    SetIsCurveOwned { t: usize, b: bool },
    SetOkToSetTol { t: usize, b: bool },
    SetFilletData { t: usize, obj: Option<usize>, b: bool },
    SetTgtLoopsOnly { t: usize, b: bool },
    AddTgtLoop { t: usize, obj: Option<usize> },
    SetSrcTol { t: usize, tol: f64 },
    SetUvCurve1 { t: usize, obj: Option<usize> },
    SetUvCurve2 { t: usize, obj: Option<usize> },
    FindInterval { t: usize, prm: f64, last: f64, tol: f64 },
    FindPc { t: usize, prm: f64, tol: f64 },
    IsCoincident { t: usize, a: f64, b: f64, tol: f64 },
    Insert { t: usize, pc: PcIn, prm: f64, last: f64, force: bool },
    RemovePc { t: usize, j: usize, pos: i32 },
    Merge { t: usize, index: usize },
    Cleanup { t: usize },
    NearVertex { t: usize, index: usize, p: [f64; 3] },
    Squeeze { t: usize },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::SetSize { t, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_size")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            OpIn::RemoveAt { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"remove_at")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::IvlSet { t, j, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"ivl_set")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::IvlSetMin { t, j, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"ivl_set_min")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::IvlSetMax { t, j, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"ivl_set_max")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::IvlReset { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"ivl_reset")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::IvlAssign { t, j, k } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"ivl_assign")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("k", k)?;
                __state.end()
            }
            OpIn::IvlNew { t, j, with, owner, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"ivl_new")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("with", with)?;
                __state.serialize_field("owner", owner)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::PcSetClass { t, j, w, class, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"pc_set_class")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("class", class)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::PcSetT { t, j, w, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"pc_set_t")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::PcSetUv { t, j, w, u, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"pc_set_uv")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::PcSetGap { t, j, w, g } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"pc_set_gap")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("g", g)?;
                __state.end()
            }
            OpIn::PcSetSss { t, j, w, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"pc_set_sss")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::PcSetPresnap { t, j, w, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"pc_set_presnap")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::PcSetSrcTol { t, j, w, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"pc_set_src_tol")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::SetCurve { t, obj, owned } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"set_curve")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("owned", owned)?;
                __state.end()
            }
            OpIn::SetSurface1 { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_surface1")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::SetSurface2 { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_surface2")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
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
            OpIn::SetIntersectData { t, s1, s2, uv2, current, ti } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"set_intersect_data")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("s1", s1)?;
                __state.serialize_field("s2", s2)?;
                __state.serialize_field("uv2", uv2)?;
                __state.serialize_field("current", current)?;
                __state.serialize_field("ti", ti)?;
                __state.end()
            }
            OpIn::SetIsCurveCurrent { t, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_is_curve_current")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::SetIgnoreTangency { t, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_ignore_tangency")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::SetIsCurveOwned { t, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_is_curve_owned")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::SetOkToSetTol { t, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_ok_to_set_tol")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::SetFilletData { t, obj, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"set_fillet_data")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::SetTgtLoopsOnly { t, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_tgt_loops_only")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::AddTgtLoop { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"add_tgt_loop")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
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
            OpIn::SetUvCurve1 { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_uv_curve1")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::SetUvCurve2 { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_uv_curve2")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::FindInterval { t, prm, last, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"find_interval")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("prm", prm)?;
                __state.serialize_field("last", last)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::FindPc { t, prm, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"find_pc")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("prm", prm)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::IsCoincident { t, a, b, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"is_coincident")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Insert { t, pc, prm, last, force } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"insert")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("pc", pc)?;
                __state.serialize_field("prm", prm)?;
                __state.serialize_field("last", last)?;
                __state.serialize_field("force", force)?;
                __state.end()
            }
            OpIn::RemovePc { t, j, pos } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"remove_pc")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("pos", pos)?;
                __state.end()
            }
            OpIn::Merge { t, index } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"merge")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("index", index)?;
                __state.end()
            }
            OpIn::Cleanup { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"cleanup")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::NearVertex { t, index, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"near_vertex")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("index", index)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Squeeze { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"squeeze")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["set_size", "remove_at", "ivl_set", "ivl_set_min", "ivl_set_max", "ivl_reset", "ivl_assign", "ivl_new", "pc_set_class", "pc_set_t", "pc_set_uv", "pc_set_gap", "pc_set_sss", "pc_set_presnap", "pc_set_src_tol", "set_curve", "set_surface1", "set_surface2", "set_face", "set_intersect_data", "set_is_curve_current", "set_ignore_tangency", "set_is_curve_owned", "set_ok_to_set_tol", "set_fillet_data", "set_tgt_loops_only", "add_tgt_loop", "set_src_tol", "set_uv_curve1", "set_uv_curve2", "find_interval", "find_pc", "is_coincident", "insert", "remove_pc", "merge", "cleanup", "near_vertex", "squeeze"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "set_size" => {
                const __FIELDS: &[&str] = &["t", "n"];
                let mut t = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetSize", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetSize {
                    t: ::serde::de::required(t, "t")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "remove_at" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::RemoveAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::RemoveAt {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "ivl_set" => {
                const __FIELDS: &[&str] = &["t", "j", "a", "b"];
                let mut t = None;
                let mut j = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlSet", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlSet {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "ivl_set_min" => {
                const __FIELDS: &[&str] = &["t", "j", "v"];
                let mut t = None;
                let mut j = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlSetMin", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlSetMin {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "ivl_set_max" => {
                const __FIELDS: &[&str] = &["t", "j", "v"];
                let mut t = None;
                let mut j = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlSetMax", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlSetMax {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "ivl_reset" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlReset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlReset {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "ivl_assign" => {
                const __FIELDS: &[&str] = &["t", "j", "k"];
                let mut t = None;
                let mut j = None;
                let mut k = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlAssign", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "k" => ::serde::de::set(&mut k, "k", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlAssign {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    k: ::serde::de::required(k, "k")?,
                })
            }
            "ivl_new" => {
                const __FIELDS: &[&str] = &["t", "j", "with", "owner", "a", "b"];
                let mut t = None;
                let mut j = None;
                let mut with = None;
                let mut owner = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlNew", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "with" => ::serde::de::set(&mut with, "with", __value)?,
                        "owner" => ::serde::de::set(&mut owner, "owner", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlNew {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    with: ::serde::de::required(with, "with")?,
                    owner: ::serde::de::required(owner, "owner")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "pc_set_class" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "class", "obj"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut class = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetClass", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetClass {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    class: ::serde::de::required(class, "class")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "pc_set_t" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "v"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetT", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetT {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "pc_set_uv" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "u", "v"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut u = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetUv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetUv {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "pc_set_gap" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "g"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut g = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetGap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "g" => ::serde::de::set(&mut g, "g", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetGap {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    g: ::serde::de::required(g, "g")?,
                })
            }
            "pc_set_sss" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "p"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetSss", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetSss {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "pc_set_presnap" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "v"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetPresnap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetPresnap {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "pc_set_src_tol" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "tol"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::PcSetSrcTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::PcSetSrcTol {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "set_curve" => {
                const __FIELDS: &[&str] = &["t", "obj", "owned"];
                let mut t = None;
                let mut obj = None;
                let mut owned = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetCurve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "owned" => ::serde::de::set(&mut owned, "owned", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetCurve {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                    owned: ::serde::de::required(owned, "owned")?,
                })
            }
            "set_surface1" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetSurface1", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetSurface1 {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "set_surface2" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetSurface2", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetSurface2 {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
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
            "set_intersect_data" => {
                const __FIELDS: &[&str] = &["t", "s1", "s2", "uv2", "current", "ti"];
                let mut t = None;
                let mut s1 = None;
                let mut s2 = None;
                let mut uv2 = None;
                let mut current = None;
                let mut ti = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetIntersectData", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "s1" => ::serde::de::set(&mut s1, "s1", __value)?,
                        "s2" => ::serde::de::set(&mut s2, "s2", __value)?,
                        "uv2" => ::serde::de::set(&mut uv2, "uv2", __value)?,
                        "current" => ::serde::de::set(&mut current, "current", __value)?,
                        "ti" => ::serde::de::set(&mut ti, "ti", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetIntersectData {
                    t: ::serde::de::required(t, "t")?,
                    s1: ::serde::de::required(s1, "s1")?,
                    s2: ::serde::de::required(s2, "s2")?,
                    uv2: ::serde::de::required(uv2, "uv2")?,
                    current: ::serde::de::required(current, "current")?,
                    ti: ::serde::de::required(ti, "ti")?,
                })
            }
            "set_is_curve_current" => {
                const __FIELDS: &[&str] = &["t", "b"];
                let mut t = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetIsCurveCurrent", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetIsCurveCurrent {
                    t: ::serde::de::required(t, "t")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "set_ignore_tangency" => {
                const __FIELDS: &[&str] = &["t", "b"];
                let mut t = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetIgnoreTangency", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetIgnoreTangency {
                    t: ::serde::de::required(t, "t")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "set_is_curve_owned" => {
                const __FIELDS: &[&str] = &["t", "b"];
                let mut t = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetIsCurveOwned", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetIsCurveOwned {
                    t: ::serde::de::required(t, "t")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "set_ok_to_set_tol" => {
                const __FIELDS: &[&str] = &["t", "b"];
                let mut t = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetOkToSetTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetOkToSetTol {
                    t: ::serde::de::required(t, "t")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "set_fillet_data" => {
                const __FIELDS: &[&str] = &["t", "obj", "b"];
                let mut t = None;
                let mut obj = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetFilletData", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetFilletData {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "set_tgt_loops_only" => {
                const __FIELDS: &[&str] = &["t", "b"];
                let mut t = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetTgtLoopsOnly", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetTgtLoopsOnly {
                    t: ::serde::de::required(t, "t")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "add_tgt_loop" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::AddTgtLoop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::AddTgtLoop {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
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
            "set_uv_curve1" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetUvCurve1", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetUvCurve1 {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "set_uv_curve2" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetUvCurve2", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetUvCurve2 {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "find_interval" => {
                const __FIELDS: &[&str] = &["t", "prm", "last", "tol"];
                let mut t = None;
                let mut prm = None;
                let mut last = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::FindInterval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        "last" => ::serde::de::set(&mut last, "last", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::FindInterval {
                    t: ::serde::de::required(t, "t")?,
                    prm: ::serde::de::required(prm, "prm")?,
                    last: ::serde::de::required(last, "last")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "find_pc" => {
                const __FIELDS: &[&str] = &["t", "prm", "tol"];
                let mut t = None;
                let mut prm = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::FindPc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::FindPc {
                    t: ::serde::de::required(t, "t")?,
                    prm: ::serde::de::required(prm, "prm")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "is_coincident" => {
                const __FIELDS: &[&str] = &["t", "a", "b", "tol"];
                let mut t = None;
                let mut a = None;
                let mut b = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IsCoincident", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IsCoincident {
                    t: ::serde::de::required(t, "t")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "insert" => {
                const __FIELDS: &[&str] = &["t", "pc", "prm", "last", "force"];
                let mut t = None;
                let mut pc = None;
                let mut prm = None;
                let mut last = None;
                let mut force = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Insert", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "pc" => ::serde::de::set(&mut pc, "pc", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        "last" => ::serde::de::set(&mut last, "last", __value)?,
                        "force" => ::serde::de::set(&mut force, "force", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Insert {
                    t: ::serde::de::required(t, "t")?,
                    pc: ::serde::de::required(pc, "pc")?,
                    prm: ::serde::de::required(prm, "prm")?,
                    last: ::serde::de::required(last, "last")?,
                    force: ::serde::de::required(force, "force")?,
                })
            }
            "remove_pc" => {
                const __FIELDS: &[&str] = &["t", "j", "pos"];
                let mut t = None;
                let mut j = None;
                let mut pos = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::RemovePc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "pos" => ::serde::de::set(&mut pos, "pos", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::RemovePc {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    pos: ::serde::de::required(pos, "pos")?,
                })
            }
            "merge" => {
                const __FIELDS: &[&str] = &["t", "index"];
                let mut t = None;
                let mut index = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Merge", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Merge {
                    t: ::serde::de::required(t, "t")?,
                    index: ::serde::de::required(index, "index")?,
                })
            }
            "cleanup" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Cleanup", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Cleanup {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "near_vertex" => {
                const __FIELDS: &[&str] = &["t", "index", "p"];
                let mut t = None;
                let mut index = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::NearVertex", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::NearVertex {
                    t: ::serde::de::required(t, "t")?,
                    index: ::serde::de::required(index, "index")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "squeeze" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Squeeze", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Squeeze {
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
    /// A real one-face B-rep (as in unit `intersect.curve_class_p4`) whose topology follows
    /// the objects in the pool.
    face: Option<FaceIn>,
    ops: Vec<OpIn>,
}

impl ::serde::Serialize for Script {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Script", 2 + usize::from(!Option::is_none(&self.face)))?;
        __state.serialize_field("objects", &self.objects)?;
        if !Option::is_none(&self.face) {
            __state.serialize_field("face", &self.face)?;
        }
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Script {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["objects", "face", "ops"];
        let mut objects = None;
        let mut face = None;
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Script", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "objects" => ::serde::de::set(&mut objects, "objects", __value)?,
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Script {
            objects: ::serde::de::required(objects, "objects")?,
            face: face.unwrap_or_default(),
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["objects", "face", "ops"]))
    }
}

// ---- objects ----------------------------------------------------------------------------

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

fn build_curve(c: &CurveIn) -> Result<Curve, HarnessError> {
    match c {
        CurveIn::Bspline(bs) => {
            let n = bs
                .cpts
                .len()
                .checked_sub(1)
                .ok_or_else(|| harness("no points"))?;
            let m = bs.u.len().checked_sub(1).ok_or_else(|| harness("no knots"))?;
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
        CurveIn::Line(l) => {
            let opts = BoundedLineOptions {
                scale: l.scale,
                inside_out: l.inside_out,
                ..BoundedLineOptions::default()
            };
            Ok(Curve::from(Line::bounded(
                v3(l.p),
                v3(l.v),
                &Extent1d::from_min_max(l.domain[0], l.domain[1]),
                &opts,
            )))
        }
        CurveIn::Conic(c) => {
            let k = Kernel::default();
            let opts = EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: c.inside_out,
            };
            let domain = Extent1d::from_min_max(c.domain[0], c.domain[1]);
            let e = match c.ry {
                Some(ry) => Ellipse::new(&k, v3(c.center), v3(c.x), v3(c.y), domain, c.rx, ry, &opts),
                None => Ellipse::new_circle(&k, v3(c.center), v3(c.x), v3(c.y), domain, c.rx, &opts),
            }
            .map_err(|e| harness(format!("conic: {e}")))?;
            Ok(Curve::from(e))
        }
    }
}

fn build_surface(s: &SurfIn) -> Result<Surface, HarnessError> {
    let net = s
        .net
        .iter()
        .map(|row| row.iter().map(|c| CPoint::new(c[0], c[1], c[2], c[3])).collect())
        .collect();
    let sur = NurbSurface::new(net, s.p, s.q, s.u.clone(), s.v.clone())
        .map_err(|e| harness(format!("surface: {e}")))?;
    let mut bs = BSplineSurface::from_nurb(sur, false);
    *bs.out_of_bounds_enabled_mut() = s.oob;
    Ok(Surface::from(bs))
}

// ---- records ----------------------------------------------------------------------------

fn op_code(o: &OpIn) -> (usize, usize) {
    match *o {
        OpIn::SetSize { t, .. } => (op::SET_SIZE, t),
        OpIn::RemoveAt { t, .. } => (op::REMOVE_AT, t),
        OpIn::IvlSet { t, .. } => (op::IVL_SET, t),
        OpIn::IvlSetMin { t, .. } => (op::IVL_SET_MIN, t),
        OpIn::IvlSetMax { t, .. } => (op::IVL_SET_MAX, t),
        OpIn::IvlReset { t, .. } => (op::IVL_RESET, t),
        OpIn::IvlAssign { t, .. } => (op::IVL_ASSIGN, t),
        OpIn::IvlNew { t, .. } => (op::IVL_NEW, t),
        OpIn::PcSetClass { t, .. } => (op::PC_SET_CLASS, t),
        OpIn::PcSetT { t, .. } => (op::PC_SET_T, t),
        OpIn::PcSetUv { t, .. } => (op::PC_SET_UV, t),
        OpIn::PcSetGap { t, .. } => (op::PC_SET_GAP, t),
        OpIn::PcSetSss { t, .. } => (op::PC_SET_SSS, t),
        OpIn::PcSetPresnap { t, .. } => (op::PC_SET_PRESNAP, t),
        OpIn::PcSetSrcTol { t, .. } => (op::PC_SET_SRC_TOL, t),
        OpIn::SetCurve { t, .. } => (op::SET_CURVE, t),
        OpIn::SetSurface1 { t, .. } => (op::SET_SURFACE1, t),
        OpIn::SetSurface2 { t, .. } => (op::SET_SURFACE2, t),
        OpIn::SetFace { t, .. } => (op::SET_FACE, t),
        OpIn::SetIntersectData { t, .. } => (op::SET_INTERSECT_DATA, t),
        OpIn::SetIsCurveCurrent { t, .. } => (op::SET_IS_CURVE_CURRENT, t),
        OpIn::SetIgnoreTangency { t, .. } => (op::SET_IGNORE_TANGENCY, t),
        OpIn::SetIsCurveOwned { t, .. } => (op::SET_IS_CURVE_OWNED, t),
        OpIn::SetOkToSetTol { t, .. } => (op::SET_OK_TO_SET_TOL, t),
        OpIn::SetFilletData { t, .. } => (op::SET_FILLET_DATA, t),
        OpIn::SetTgtLoopsOnly { t, .. } => (op::SET_TGT_LOOPS_ONLY, t),
        OpIn::AddTgtLoop { t, .. } => (op::ADD_TGT_LOOP, t),
        OpIn::SetSrcTol { t, .. } => (op::SET_SRC_TOL, t),
        OpIn::SetUvCurve1 { t, .. } => (op::SET_UV_CURVE1, t),
        OpIn::SetUvCurve2 { t, .. } => (op::SET_UV_CURVE2, t),
        OpIn::FindInterval { t, .. } => (op::FIND_INTERVAL, t),
        OpIn::FindPc { t, .. } => (op::FIND_PC, t),
        OpIn::IsCoincident { t, .. } => (op::IS_COINCIDENT, t),
        OpIn::Insert { t, .. } => (op::INSERT, t),
        OpIn::RemovePc { t, .. } => (op::REMOVE_PC, t),
        OpIn::Merge { t, .. } => (op::MERGE, t),
        OpIn::Cleanup { t } => (op::CLEANUP, t),
        OpIn::NearVertex { t, .. } => (op::NEAR_VERTEX, t),
        OpIn::Squeeze { t } => (op::SQUEEZE, t),
    }
}

// ---- Rust side --------------------------------------------------------------------------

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
    /// A real B-rep whose entities are the pool handles from `first` on; the other topology
    /// handles are bare stand-ins.
    topo: Option<PoolTopology>,
    /// Without `topo`: the vertex, edge and face stand-ins as B-rep records
    /// ([`BareTopology`]).
    bare: BareTopology,
    /// The notification records and attributes of the B-rep edits
    /// ([`MergeIntervalBrep`]: `Combine`'s `SmVertex::SetPoint`).
    records: solidcore::topology::topology::NotifyRecords,
    attributes: AttributeStore,
}

/// The identity of an edge's curve (none of this unit's edits makes one).
fn pool_curve_ref(e: EdgeId, kind: i64) -> ObjectRef {
    ObjectRef {
        key: ObjectKey(((kind as u64) << 32) | u64::from(e.index())),
        type_code: kind,
    }
}

impl ClassGeometryMut<H> for Pool {
    fn curve_mut(&mut self, o: H) -> Option<&mut Curve> {
        match self.objs.get_mut(o.0) {
            Some(PoolObj::Curve(c)) => Some(c),
            _ => None,
        }
    }
    fn topology_entity_mut(&mut self, o: H) -> Option<(&mut Brep, EntityRef)> {
        if let Some(t) = self.topo.as_mut() {
            let e = *t.entities.get(o.0.checked_sub(t.first)?)?;
            Some((&mut t.brep, e))
        } else {
            let e = self.bare.ent(o.0)?;
            Some((&mut self.bare.brep, e))
        }
    }
}

/// The B-rep of the pool's topology handles, for the vertex move of `Combine` in
/// `InsertPointClass` ([`CurveClassification::insert_point_class_mut`]).
impl MergeIntervalBrep<H> for Pool {
    fn merge_context(&mut self, o: H) -> Option<MergeContext<'_, H>> {
        let handles = self.handles.clone();
        let (brep, target, handle): (&mut Brep, EntityRef, Box<dyn Fn(EntityRef) -> H>) =
            if let Some(t) = self.topo.as_mut() {
                let target = *t.entities.get(o.0.checked_sub(t.first)?)?;
                let (first, entities) = (t.first, t.entities.clone());
                let handle = move |e: EntityRef| {
                    entities
                        .iter()
                        .position(|x| *x == e)
                        .and_then(|i| handles.get(first + i).copied())
                        .unwrap_or(H(usize::MAX, ClassObjectKind::Other))
                };
                (&mut t.brep, target, Box::new(handle))
            } else {
                let target = self.bare.ent(o.0)?;
                let ents = self.bare.ents.clone();
                let handle = move |e: EntityRef| {
                    ents.iter()
                        .position(|t| *t == Some(e))
                        .and_then(|i| handles.get(i).copied())
                        .unwrap_or(H(usize::MAX, ClassObjectKind::Other))
                };
                (&mut self.bare.brep, target, Box::new(handle))
            };
        Some(MergeContext {
            brep,
            target,
            handle,
            notifications: NotifyEnv {
                records: &mut self.records,
                attributes: &mut self.attributes,
                context: None,
                key_of: &super::boolean_topology_intersector_p1::p9_entity_ref,
            },
            curve_ref: &pool_curve_ref,
        })
    }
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
        match self.topo {
            Some(_) => match self.entity(o)? {
                (b, EntityRef::Vertex(v)) => b.vertex(v).ok().map(|r| r.point),
                _ => None,
            },
            None => self.bare.vertex_point(o.0),
        }
    }
    fn topology_zone_tol_3d(&self, o: H) -> Option<f64> {
        if self.topo.is_none() {
            return self.bare.zone_tol_3d(o.0);
        }
        match self.entity(o)? {
            (b, EntityRef::Vertex(v)) => b.vertex(v).ok().map(|r| r.tolerance),
            (b, EntityRef::Edge(e)) => b.edge(e).ok().map(|r| r.tolerance),
            (b, EntityRef::Face(f)) => b.face(f).ok().map(|r| r.tolerance),
            _ => None,
        }
    }
    fn topology_entity(&self, o: H) -> Option<(&Brep, EntityRef)> {
        match self.topo {
            Some(_) => self.entity(o),
            None => self.bare.entity(o.0),
        }
    }
    fn topology_handle(&self, e: EntityRef) -> Option<H> {
        let Some(t) = self.topo.as_ref() else {
            return self.handles.get(self.bare.index_of(e)?).copied();
        };
        let i = t.entities.iter().position(|x| *x == e)?;
        self.handles.get(t.first + i).copied()
    }
}

impl Pool {
    /// The B-rep entity of handle `o`, if it is one.
    fn entity(&self, o: H) -> Option<(&Brep, EntityRef)> {
        let t = self.topo.as_ref()?;
        let e = *t.entities.get(o.0.checked_sub(t.first)?)?;
        Some((&t.brep, e))
    }

    fn handle(&self, i: Option<usize>) -> Result<Option<H>, HarnessError> {
        i.map(|i| {
            self.handles
                .get(i)
                .copied()
                .ok_or_else(|| harness("object index out of range"))
        })
        .transpose()
    }
}

fn class_kind_of(k: usize) -> ClassObjectKind {
    match k {
        kind::CURVE => ClassObjectKind::Curve,
        kind::PLANE | kind::BSURF => ClassObjectKind::Surface,
        kind::POINT => ClassObjectKind::Point,
        kind::VERTEX => ClassObjectKind::Vertex,
        kind::EDGE => ClassObjectKind::Edge,
        kind::FACE => ClassObjectKind::Face,
        kind::LOOP => ClassObjectKind::Loop,
        _ => ClassObjectKind::Other,
    }
}

fn obj_kind(o: &ObjIn) -> usize {
    match o {
        ObjIn::Curve(_) => kind::CURVE,
        ObjIn::Plane { .. } => kind::PLANE,
        ObjIn::Bsurf(_) => kind::BSURF,
        ObjIn::Point(_) => kind::POINT,
        ObjIn::Vertex => kind::VERTEX,
        ObjIn::Edge(_) => kind::EDGE,
        ObjIn::Face(_) => kind::FACE,
        ObjIn::Loop => kind::LOOP,
        ObjIn::Other => kind::OTHER,
    }
}

fn build_pool(objects: &[ObjIn]) -> Result<Pool, HarnessError> {
    let mut pool = Pool {
        objs: Vec::new(),
        handles: Vec::new(),
        topo: None,
        bare: BareTopology::default(),
        records: solidcore::topology::topology::NotifyRecords::new(),
        attributes: AttributeStore::default(),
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
        pool.bare
            .push(class_kind_of(obj_kind(o)), curve, surface)?;
        let obj = match o {
            ObjIn::Curve(c) => PoolObj::Curve(build_curve(c)?),
            ObjIn::Plane { o, n } => {
                PoolObj::Surface(Surface::from(Plane::from_normal(v3(*o), v3(*n))))
            }
            ObjIn::Bsurf(s) => PoolObj::Surface(build_surface(s)?),
            ObjIn::Point(p) => PoolObj::Point(v3(*p)),
            _ => PoolObj::Bare,
        };
        pool.objs.push(obj);
        pool.handles.push(H(i, class_kind_of(obj_kind(o))));
    }
    Ok(pool)
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        _ => -1.0,
    }
}

/// A Rust failure: deferred for `Unported`, refused with the status of an operation
/// upstream never fails on, undefined upstream for an op outside its input contract
/// ([`undefined_upstream`]), a harness error otherwise.
enum Fail {
    Deferred(Box<Output>),
    Refused(f64),
    Undefined(&'static str),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// The output of a case refused with status `s`.
fn refused(s: f64) -> Output {
    Output::err(format!("refused_{s}"))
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

/// The value, or the case refused with the status (an operation upstream cannot fail: the
/// input is undefined upstream).
fn must<T>(r: solidcore::Result<T>) -> Result<T, Fail> {
    st(r)?.map_err(Fail::Refused)
}

fn id(h: Option<H>) -> f64 {
    h.map_or(-1.0, |h| h.0 as f64)
}

fn put_pc(o: &mut Vec<f64>, pc: &PointClassification<H>) {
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
    o.push(pc.src_zone_tol_3d());
}

fn put_cc(o: &mut Vec<f64>, k: &Kernel, cc: &CurveClassification<H>) {
    o.push(cc.size() as f64);
    let ivl = cc.interval();
    o.extend([ivl.min(), ivl.max()]);
    o.push(cc_mod::src_zone_tol_3d_of(k, Some(cc)));
    o.extend([
        b(cc.is_curve_owned()),
        b(cc.is_curve_current()),
        b(cc.ignore_tangency()),
        b(cc.doing_cross_hatch()),
        b(cc.doing_fillets()),
        b(cc.ok_to_set_tolerance()),
        b(cc.tgt_loops_only()),
    ]);
    o.extend([
        id(cc.curve()),
        id(cc.uv_curve1()),
        id(cc.uv_curve2()),
        id(cc.any_uv_curve1()),
        id(cc.any_uv_curve2()),
        id(cc.surface1()),
        id(cc.surface2()),
        id(cc.face()),
        id(cc.topology_intersector()),
        id(cc.other_classification()),
    ]);
    o.push(cc.tgt_loops().len() as f64);
    o.extend(cc.tgt_loops().iter().map(|h| h.0 as f64));
    for ivl in cc.intervals() {
        o.extend([ivl.min(), ivl.max()]);
        put_pc(o, &ivl.start);
        put_pc(o, &ivl.mid);
        put_pc(o, &ivl.end);
    }
}

fn pc_mut(ivl: &mut CurveInterval<H>, w: usize) -> Result<&mut PointClassification<H>, HarnessError> {
    match w {
        0 => Ok(&mut ivl.start),
        1 => Ok(&mut ivl.mid),
        2 => Ok(&mut ivl.end),
        _ => Err(harness("bad point classification")),
    }
}

/// `SmIntervalPosition` of an upstream value.
fn position(code: i32) -> Result<IntervalPosition, HarnessError> {
    match code {
        0 => Ok(IntervalPosition::Uninit),
        1 => Ok(IntervalPosition::Start),
        2 => Ok(IntervalPosition::Inside),
        3 => Ok(IntervalPosition::End),
        4 => Ok(IntervalPosition::Outside),
        _ => Err(harness("bad interval position")),
    }
}

/// The point classification of a [`PcIn`].
fn build_pc(k: &Kernel, pool: &Pool, p: &PcIn) -> Result<PointClassification<H>, HarnessError> {
    let mut pc = PointClassification::new(0.0);
    let c = PointClassType::from_code(p.class).ok_or_else(|| harness("bad class"))?;
    pc.set_class_object(c, pool.handle(p.obj)?);
    pc.set_t_param(p.t, false);
    pc.set_gap_3d(p.gap);
    pc.set_pre_snap_param(p.presnap);
    pc.set_src_zone_tol_3d(zone_tol3d(k, p.tol));
    if let Some(s) = p.sss {
        pc.set_sss_point(v3(s));
    }
    Ok(pc)
}

// ---- input contract ---------------------------------------------------------------------

/// The shim's `Pool::get`: no object is fine, an index out of range or of a kind not in
/// `want` (any kind for an empty `want`) is not.
fn pool_get(pool: &Pool, i: Option<usize>, want: &[ClassObjectKind]) -> bool {
    i.is_none_or(|i| pool.handles.get(i).is_some_and(|h| want.is_empty() || want.contains(&h.1)))
}

fn kind_of(o: Option<H>) -> Option<ClassObjectKind> {
    o.map(|h| h.1)
}

/// Whether `o` is an entity of the one-face B-rep (not a stand-in).
fn is_real(pool: &Pool, o: Option<H>) -> bool {
    o.is_some_and(|h| pool.topo.as_ref().is_some_and(|t| h.0 >= t.first))
}

/// No interval end is an `SmPoint3d` (its zone tolerance would be taken of a non-object).
fn pcs_ok(cc: &CurveClassification<H>) -> bool {
    (0..cc.size()).all(|i| {
        cc.at(i).is_ok_and(|v| {
            kind_of(v.start.object()) != Some(ClassObjectKind::Point)
                && kind_of(v.end.object()) != Some(ClassObjectKind::Point)
        })
    })
}

/// An edge classification on a bare stand-in edge (its topology walks are undefined).
fn stand_in_edge(pool: &Pool, pc: &PointClassification<H>) -> bool {
    pc.point_class() == PointClassType::Edge && !is_real(pool, pc.object())
}

fn has_stand_in_edge(pool: &Pool, cc: &CurveClassification<H>) -> bool {
    (0..cc.size()).any(|i| {
        cc.at(i).is_ok_and(|v| [&v.start, &v.mid, &v.end].into_iter().any(|pc| stand_in_edge(pool, pc)))
    })
}

/// `FindInterval(param)` is defined: an interval and, unless the parameter snaps to an
/// interval boundary within `SM_EFF_ZERO_PARAM` before the curve is used, a curve.
fn find_ok(cc: &CurveClassification<H>, param: f64) -> bool {
    let n = cc.size();
    if n == 0 {
        return false;
    }
    if cc.curve().is_some() {
        return true;
    }
    let eps = eff_zero_param();
    let ivl = |i: usize| cc.at(i).map(|v| v.interval);
    let (Ok(first), Ok(last)) = (ivl(0), ivl(n - 1)) else { return false };
    if param < first.min() - eps || param > last.max() + eps {
        return false;
    }
    for i in 0..n {
        let Ok(v) = ivl(i) else { return false };
        if param > v.max() + if i == n - 1 { eps } else { 0.0 } {
            continue;
        }
        if param > v.max() - eps {
            return true;
        }
        return param >= v.min() - eps && param < v.min() + eps;
    }
    false
}

fn curve_dim(pool: &Pool, cc: &CurveClassification<H>) -> Option<u64> {
    cc.curve().and_then(|h| pool.curve(h)).map(Curve::dim)
}

/// Why op `x` on the current classifications is undefined upstream: the run-time checks of
/// the reference's shim, evaluated on the state the ops before it left (a precondition of
/// `x`, never its result). `None` when it is defined.
#[allow(clippy::too_many_lines)]
fn undefined_upstream(
    k: &Kernel,
    pool: &Pool,
    ccs: &[CurveClassification<H>; 2],
    x: &OpIn,
) -> Result<Option<&'static str>, Fail> {
    use ClassObjectKind as K;
    let (_, t) = op_code(x);
    let (Some(cc), Some(other)) = (ccs.get(t), 1usize.checked_sub(t).and_then(|o| ccs.get(o))) else {
        return Ok(Some("target"));
    };
    let size = cc.size();
    let srf = [K::Surface];
    let bad = |b: bool, why: &'static str| Ok(b.then_some(why));
    match x {
        OpIn::SetSize { n, .. } => bad(*n > 64, "size"),
        OpIn::RemoveAt { j, .. } => bad(size == 0 || *j > 64, "remove index"),
        OpIn::IvlSet { j, .. }
        | OpIn::IvlSetMin { j, .. }
        | OpIn::IvlSetMax { j, .. }
        | OpIn::IvlReset { j, .. }
        | OpIn::IvlNew { j, .. } => bad(*j >= size, "interval index"),
        OpIn::IvlAssign { j, k: kk, .. } => bad(*j >= size || *kk >= other.size(), "interval index"),
        OpIn::PcSetClass { j, w, class, obj, .. } => {
            if *j >= size || *w > 2 {
                return bad(true, "interval index");
            }
            let want = match class {
                100 | 110 => None,
                102 => Some(K::Face),
                103 => Some(K::Edge),
                104 => Some(K::Vertex),
                105 => Some(K::Point),
                106 => Some(K::Curve),
                107 => Some(K::Surface),
                _ => return bad(true, "class"),
            };
            if !pool_get(pool, *obj, &[]) {
                return bad(true, "object index");
            }
            let got = obj.and_then(|i| pool.handles.get(i)).map(|h| h.1);
            bad(got.is_some() && got != want, "class object kind")
        }
        OpIn::PcSetT { j, w, .. }
        | OpIn::PcSetUv { j, w, .. }
        | OpIn::PcSetGap { j, w, .. }
        | OpIn::PcSetSss { j, w, .. }
        | OpIn::PcSetPresnap { j, w, .. }
        | OpIn::PcSetSrcTol { j, w, .. } => bad(*j >= size || *w > 2, "interval index"),
        OpIn::SetCurve { obj, .. } | OpIn::SetUvCurve1 { obj, .. } | OpIn::SetUvCurve2 { obj, .. } => {
            bad(!pool_get(pool, *obj, &[K::Curve]), "object kind")
        }
        OpIn::SetSurface1 { obj, .. } | OpIn::SetSurface2 { obj, .. } => {
            bad(!pool_get(pool, *obj, &srf), "object kind")
        }
        OpIn::SetFace { obj, .. } => bad(!pool_get(pool, *obj, &[K::Face]), "object kind"),
        OpIn::SetIntersectData { s1, s2, uv2, ti, .. } => bad(
            !(pool_get(pool, *s1, &srf)
                && pool_get(pool, *s2, &srf)
                && pool_get(pool, *uv2, &[K::Curve])
                && pool_get(pool, *ti, &[K::Other])),
            "object kind",
        ),
        OpIn::SetFilletData { obj, .. } => bad(!pool_get(pool, *obj, &[K::Other]), "object kind"),
        OpIn::AddTgtLoop { obj, .. } => bad(obj.is_none() || !pool_get(pool, *obj, &[K::Loop]), "object kind"),
        OpIn::FindInterval { prm, .. } | OpIn::FindPc { prm, .. } => bad(!find_ok(cc, *prm), "FindInterval"),
        OpIn::IsCoincident { a, b: bb, tol, .. } => {
            if !pcs_ok(cc) {
                return bad(true, "point object tolerance");
            }
            let e = Extent1d::from_min_max(*a, *bb);
            let (lo, hi) = (e.min(), e.max());
            if size == 0 || !find_ok(cc, lo) || !find_ok(cc, hi) {
                return bad(true, "FindInterval");
            }
            // the walk over [index1, index2] (index2 - 1 wraps unsigned) past the intervals
            // a failed search leaves its initial index (no interval) and position (outside)
            let tol = zone_tol3d(k, *tol);
            let found = |p: f64| {
                cc.find_interval(k, pool, p, BIG, tol)
                    .map_or((NO_INTERVAL, IntervalPosition::Outside), |f| (f.index, f.position))
            };
            let ((i1, p1), (i2, p2)) = (found(lo), found(hi));
            let i1 = i1.wrapping_add(usize::from(p1 == IntervalPosition::End));
            let i2 = i2.wrapping_sub(usize::from(p2 == IntervalPosition::Start));
            let mut ii = i1;
            while ii <= i2 {
                let Ok(v) = cc.at(ii) else { return bad(true, "coincidence walk") };
                if v.mid.point_class() != PointClassType::Edge {
                    break;
                }
                ii += 1;
            }
            Ok(None)
        }
        OpIn::Insert { pc, prm, last, force, .. } => {
            if !pool_get(pool, pc.obj, &[]) {
                return bad(true, "object index");
            }
            let new = build_pc(k, pool, pc)?;
            if size == 0
                || cc.curve().is_none()
                || !pcs_ok(cc)
                || kind_of(new.object()) == Some(K::Point)
                || !find_ok(cc, *prm)
            {
                return bad(true, "insert");
            }
            if !*force {
                let Ok(tol) = new.obj_zone_tol_3d(k, pool) else { return Ok(None) };
                if let Ok(f) = cc.find_interval(k, pool, *prm, *last, tol) {
                    let at = match f.position {
                        IntervalPosition::Start => cc.at(f.index).ok().map(|v| v.start),
                        IntervalPosition::End => cc.at(f.index).ok().map(|v| v.end),
                        _ => None,
                    };
                    if let Some(b) = at {
                        let (bt, nt) = (b.point_class(), new.point_class());
                        let pair = matches!(
                            (bt, nt),
                            (PointClassType::Vertex, PointClassType::Edge) | (PointClassType::Edge, PointClassType::Vertex)
                        );
                        if pair && !(is_real(pool, b.object()) && is_real(pool, new.object())) {
                            return bad(true, "vertex/edge walk of a stand-in edge");
                        }
                    }
                }
            }
            Ok(None)
        }
        OpIn::RemovePc { j, .. } => bad(*j > 64, "index"),
        OpIn::Merge { index, .. } => {
            if size == 0 || *index > size || cc.curve().is_none() || !pcs_ok(cc) {
                return bad(true, "merge");
            }
            let pc = if *index == size { cc.at(size - 1).map(|v| v.end) } else { cc.at(*index).map(|v| v.start) };
            let c = pc.map_or(-1, |p| p.point_class().code());
            bad(!matches!(c, 100 | 110 | 105 | 106 | 107), "merge into topology")
        }
        OpIn::Cleanup { .. } => {
            let dims = |c: &CurveClassification<H>| curve_dim(pool, c) == Some(3);
            if size > 0 {
                bad(
                    other.size() < size
                        || !dims(cc)
                        || !dims(other)
                        || !pcs_ok(cc)
                        || !pcs_ok(other)
                        || has_stand_in_edge(pool, cc)
                        || has_stand_in_edge(pool, other),
                    "cleanup",
                )
            } else {
                bad(!dims(cc), "cleanup")
            }
        }
        OpIn::NearVertex { index, .. } => {
            if size == 0 || *index > size || cc.curve().is_none() || !pcs_ok(cc) {
                return bad(true, "near vertex");
            }
            let pc = if *index == size { cc.at(size - 1).map(|v| v.end) } else { cc.at(*index).map(|v| v.start) };
            bad(pc.is_ok_and(|p| stand_in_edge(pool, &p)), "stand-in edge walk")
        }
        OpIn::Squeeze { .. } => {
            if size > 0 && (other.size() == 0 || other.curve().is_none()) {
                return bad(true, "squeeze");
            }
            if !pcs_ok(cc) || !pcs_ok(other) {
                return bad(true, "point object tolerance");
            }
            let ok = (0..size).all(|j| {
                cc.at(j).is_ok_and(|v| find_ok(other, v.interval.min()) && find_ok(other, v.interval.max()))
            });
            bad(!ok, "FindInterval")
        }
        OpIn::SetIsCurveCurrent { .. }
        | OpIn::SetIgnoreTangency { .. }
        | OpIn::SetIsCurveOwned { .. }
        | OpIn::SetOkToSetTol { .. }
        | OpIn::SetTgtLoopsOnly { .. }
        | OpIn::SetSrcTol { .. } => Ok(None),
    }
}

/// Whether every op of `s` keeps its input contract ([`undefined_upstream`]).
fn keeps_contract(s: &Script) -> bool {
    s.face.as_ref().is_none_or(face_keeps_contract) && !matches!(rust_run(s), Err(Fail::Undefined(_)))
}

#[allow(clippy::too_many_lines)]
fn rust_run(s: &Script) -> Result<Vec<f64>, Fail> {
    rust_run_inspected(s, &mut |_, _, _, _| {})
}

/// The state a script op runs on: the kernel, the pool, both classifications and the op.
type Inspect<'a> = dyn FnMut(&Kernel, &Pool, &[CurveClassification<H>; 2], &OpIn) + 'a;

/// [`rust_run`], showing `inspect` the state before each op (for the certificates in the
/// tests).
fn rust_run_inspected(s: &Script, inspect: &mut Inspect<'_>) -> Result<Vec<f64>, Fail> {
    let mut k = Kernel::default();
    let mut pool = build_pool(&s.objects)?;
    if let Some(face) = &s.face {
        add_face(&k, &mut pool, face)?;
    }
    let mut ccs: [CurveClassification<H>; 2] =
        [CurveClassification::new(&k), CurveClassification::new(&k)];
    let mut o: Vec<f64> = Vec::new();
    let mut deferred: Option<Box<Output>> = None;
    for (n_op, x) in s.ops.iter().enumerate() {
        if let Some(why) = undefined_upstream(&k, &pool, &ccs, x)? {
            return Err(Fail::Undefined(why));
        }
        inspect(&k, &pool, &ccs, x);
        let mut step = || -> Result<(), Fail> {
            let (code, t) = op_code(x);
            if t > 1 {
                return Err(harness("bad target").into());
            }
            let other = ccs.get(1 - t).cloned().ok_or_else(|| harness("bad target"))?;
            o.push(code as f64);
            {
                let cc = ccs.get_mut(t).ok_or_else(|| harness("bad target"))?;
                match x {
                    OpIn::SetSize { n, .. } => {
                        must(cc.set_size(&k, *n))?;
                        o.push(0.0);
                    }
                    OpIn::RemoveAt { j, .. } => {
                        must(cc.remove_at(*j))?;
                        o.push(0.0);
                    }
                    OpIn::IvlSet { j, a, b: bb, .. } => {
                        must(cc.at_mut(*j))?.set_interval(&Extent1d::from_min_max(*a, *bb));
                        o.push(0.0);
                    }
                    OpIn::IvlSetMin { j, v, .. } => {
                        let r = must(cc.at_mut(*j))?.set_interval_min(*v);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::IvlSetMax { j, v, .. } => {
                        let r = must(cc.at_mut(*j))?.set_interval_max(*v);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::IvlReset { j, .. } => {
                        must(cc.at_mut(*j))?.reset(&k);
                        o.push(0.0);
                    }
                    OpIn::IvlAssign { j, k: kk, .. } => {
                        let src = *must(other.at(*kk))?;
                        *must(cc.at_mut(*j))? = src;
                        o.push(0.0);
                    }
                    OpIn::IvlNew {
                        j, with, owner, a, b: bb, ..
                    } => {
                        let owner_cc = owner.then_some(&*cc);
                        let ivl = if *with {
                            CurveInterval::with_interval(&k, &Extent1d::from_min_max(*a, *bb), owner_cc)
                        } else {
                            CurveInterval::new(&k, owner_cc)
                        };
                        *must(cc.at_mut(*j))? = ivl;
                        o.push(0.0);
                    }
                    OpIn::PcSetClass { j, w, class, obj, .. } => {
                        let c = PointClassType::from_code(*class).ok_or_else(|| harness("bad class"))?;
                        let h = pool.handle(*obj)?;
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_class_object(c, h);
                        o.push(0.0);
                    }
                    OpIn::PcSetT { j, w, v, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_t_param(*v, false);
                        o.push(0.0);
                    }
                    OpIn::PcSetUv { j, w, u, v, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_uv_param(solidcore::math::Point2::new(*u, *v));
                        o.push(0.0);
                    }
                    OpIn::PcSetGap { j, w, g, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_gap_3d(*g);
                        o.push(0.0);
                    }
                    OpIn::PcSetSss { j, w, p, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_sss_point(v3(*p));
                        o.push(0.0);
                    }
                    OpIn::PcSetPresnap { j, w, v, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_pre_snap_param(*v);
                        o.push(0.0);
                    }
                    OpIn::PcSetSrcTol { j, w, tol, .. } => {
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_src_zone_tol_3d(zone_tol3d(&k, *tol));
                        o.push(0.0);
                    }
                    OpIn::SetCurve { obj, owned, .. } => {
                        cc.set_curve(pool.handle(*obj)?, *owned);
                        o.push(0.0);
                    }
                    OpIn::SetSurface1 { obj, .. } => {
                        cc.set_surface1(pool.handle(*obj)?);
                        o.push(0.0);
                    }
                    OpIn::SetSurface2 { obj, .. } => {
                        cc.set_surface2(pool.handle(*obj)?);
                        o.push(0.0);
                    }
                    OpIn::SetFace { obj, .. } => {
                        cc.set_face(pool.handle(*obj)?);
                        o.push(0.0);
                    }
                    OpIn::SetIntersectData {
                        s1, s2, uv2, current, ti, ..
                    } => {
                        cc.set_intersect_data(
                            pool.handle(*s1)?,
                            pool.handle(*s2)?,
                            pool.handle(*uv2)?,
                            *current,
                            pool.handle(*ti)?,
                        );
                        o.push(0.0);
                    }
                    OpIn::SetIsCurveCurrent { b: x, .. } => {
                        cc.set_is_curve_current(*x);
                        o.push(0.0);
                    }
                    OpIn::SetIgnoreTangency { b: x, .. } => {
                        cc.set_ignore_tangency(*x);
                        o.push(0.0);
                    }
                    OpIn::SetIsCurveOwned { b: x, .. } => {
                        cc.set_is_curve_owned(*x);
                        o.push(0.0);
                    }
                    OpIn::SetOkToSetTol { b: x, .. } => {
                        cc.set_ok_to_set_tolerance(*x);
                        o.push(0.0);
                    }
                    OpIn::SetFilletData { obj, b: x, .. } => {
                        cc.set_fillet_data(pool.handle(*obj)?, *x);
                        o.push(0.0);
                    }
                    OpIn::SetTgtLoopsOnly { b: x, .. } => {
                        cc.set_tgt_loops_only(*x);
                        o.push(0.0);
                    }
                    OpIn::AddTgtLoop { obj, .. } => {
                        let h = pool.handle(*obj)?.ok_or_else(|| harness("no loop"))?;
                        cc.add_tgt_loop(h);
                        o.push(0.0);
                    }
                    OpIn::SetSrcTol { tol, .. } => {
                        cc.set_src_zone_tol_3d(zone_tol3d(&k, *tol));
                        o.push(0.0);
                    }
                    OpIn::SetUvCurve1 { obj, .. } => {
                        cc.set_uv_curve1(pool.handle(*obj)?);
                        o.push(0.0);
                    }
                    OpIn::SetUvCurve2 { obj, .. } => {
                        cc.set_uv_curve2(pool.handle(*obj)?);
                        o.push(0.0);
                    }
                    OpIn::FindInterval { prm, last, tol, .. } => {
                        let r = cc.find_interval(&k, &pool, *prm, *last, zone_tol3d(&k, *tol));
                        match st(r)? {
                            Ok(f) => o.extend([0.0, f.index as f64, f.end_dist_3d, f64::from(f.position.code())]),
                            Err(s) => o.push(s),
                        }
                    }
                    OpIn::FindPc { prm, tol, .. } => {
                        let r = cc.find_point_class(&k, &pool, *prm, zone_tol3d(&k, *tol));
                        match st(r)? {
                            Ok(pc) => {
                                o.push(0.0);
                                put_pc(&mut o, &pc);
                            }
                            Err(s) => o.push(s),
                        }
                    }
                    OpIn::IsCoincident { a, b: bb, tol, .. } => {
                        let r = cc.is_coincident(&k, &pool, &Extent1d::from_min_max(*a, *bb), zone_tol3d(&k, *tol));
                        match st(r)? {
                            Ok(flag) => o.extend([0.0, b(flag)]),
                            Err(s) => o.push(s),
                        }
                    }
                    OpIn::Insert { pc, prm, last, force, .. } => {
                        let pc = build_pc(&k, &pool, pc)?;
                        // a merge's surf/surf/surf point moves a vertex
                        // (`Combine`'s SmVertex::SetPoint), as in the shim
                        let r = cc
                            .insert_point_class_mut(&mut k, &mut pool, &pc, *prm, *last, *force);
                        match st(r)? {
                            Ok(made) => o.extend([0.0, b(made)]),
                            Err(s) => o.push(s),
                        }
                        // every vertex object's point: a merged surf/surf/surf point
                        // moves one (`Combine`'s SmVertex::SetPoint)
                        for h in &pool.handles {
                            if h.1 == ClassObjectKind::Vertex {
                                // a stand-in next to the real B-rep is a bare record
                                let p = pool
                                    .classification_vertex_point(*h)
                                    .or_else(|| pool.bare.vertex_point(h.0))
                                    .ok_or_else(|| harness("vertex object without a point"))?;
                                o.extend([p.x, p.y, p.z]);
                            }
                        }
                    }
                    OpIn::RemovePc { j, pos, .. } => {
                        let r = cc.remove_point_class(*j, position(*pos)?);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::Merge { index, .. } => {
                        let r = cc.merge_point_class(&k, &pool, *index, None, None);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::NearVertex { index, p, .. } => {
                        let r = change_edge_point_class_to_near_vertex(&k, &pool, *index, cc, v3(*p));
                        match st(r)? {
                            Ok(changed) => o.extend([0.0, b(changed)]),
                            Err(s) => o.push(s),
                        }
                    }
                    OpIn::Cleanup { .. } | OpIn::Squeeze { .. } => {}
                }
            }
            // the ops on both classifications (they edit `other` too)
            if matches!(x, OpIn::Cleanup { .. } | OpIn::Squeeze { .. }) {
                let mut a = ccs.get(t).cloned().ok_or_else(|| harness("bad target"))?;
                let mut c = other;
                let r = if matches!(x, OpIn::Cleanup { .. }) {
                    a.cleanup_and_validate(&k, &pool, &mut c)
                } else {
                    fix_problems_by_squeezing(&k, &pool, &mut a, &mut c)
                };
                o.push(st(r)?.err().unwrap_or(0.0));
                put_cc(&mut o, &k, &c);
                if let Some(slot) = ccs.get_mut(t) {
                    *slot = a;
                }
                if let Some(slot) = ccs.get_mut(1 - t) {
                    *slot = c;
                }
            }
            let cc = ccs.get(t).cloned().ok_or_else(|| harness("bad target"))?;
            put_cc(&mut o, &k, &cc);
            Ok(())
        };
        match step() {
            Ok(()) => {}
            Err(Fail::Deferred(d)) => {
                // the classification is not changed by the unported callee: later ops would
                // run on another state than the C++ ones
                deferred = Some(d);
                break;
            }
            Err(e @ (Fail::Refused(_) | Fail::Undefined(_))) => return Err(e),
            Err(Fail::Harness(e)) => {
                return Err(Fail::Harness(harness(format!("op {n_op} ({x:?}): {e}"))))
            }
        }
    }
    match deferred {
        Some(d) => Err(Fail::Deferred(d)),
        None => Ok(o),
    }
}

fn rust(s: &Script) -> Result<Output, HarnessError> {
    match rust_run(s) {
        Ok(v) => Ok(Output::new().values("out", v)),
        Err(Fail::Deferred(d)) => Ok(*d),
        Err(Fail::Refused(s)) => Ok(refused(s)),
        Err(Fail::Undefined(why)) => Ok(Output::err(format!("undefined_upstream: {why}"))),
        Err(Fail::Harness(e)) => Err(e),
    }
}

/// Appends the topology of `face`'s one-face B-rep to the pool, in the shim's order.
fn add_face(k: &Kernel, pool: &mut Pool, face: &FaceIn) -> Result<(), HarnessError> {
    let (mut b, f) = face_brep(k, face)?;
    // the down face use's loops, so that edge mates (an edge's end vertex) exist as upstream
    hfp::add_down_side(&mut b, f)?;
    let first = pool.handles.len();
    let mut entities = Vec::new();
    for (e, _) in topology_entities(&b, f)? {
        let ck = match e {
            EntityRef::Face(_) => ClassObjectKind::Face,
            EntityRef::Loop(_) => ClassObjectKind::Loop,
            EntityRef::Edge(_) => ClassObjectKind::Edge,
            EntityRef::Vertex(_) => ClassObjectKind::Vertex,
            EntityRef::Edgeuse(_) => ClassObjectKind::Edgeuse,
            _ => ClassObjectKind::Other,
        };
        pool.handles.push(H(pool.objs.len(), ck));
        pool.objs.push(PoolObj::Bare);
        entities.push(e);
    }
    pool.topo = Some(PoolTopology { brep: b, first, entities });
    Ok(())
}

// ---- generation -------------------------------------------------------------------------

/// The kinds of the pool objects (the script objects, then the face's topology).
struct Kinds {
    kinds: Vec<usize>,
    n_obj: usize,
}

impl Kinds {
    fn new(objects: &[ObjIn], face: Option<&FaceIn>) -> Self {
        let mut kinds: Vec<usize> = objects.iter().map(obj_kind).collect();
        if let Some(f) = face {
            kinds.extend(topology_kinds(f));
        }
        Self { kinds, n_obj: objects.len() }
    }

    /// Pool indices of the objects of kind `k`; with a face, only its real topology of that
    /// kind when it has any (a stand-in among them would defer the whole script).
    fn of(&self, k: usize) -> Vec<usize> {
        let all: Vec<usize> = (0..self.kinds.len())
            .filter(|&i| self.kinds.get(i) == Some(&k))
            .collect();
        let real: Vec<usize> = all.iter().copied().filter(|&i| i >= self.n_obj).collect();
        if real.is_empty() {
            all
        } else {
            real
        }
    }
}

fn rp(rng: &mut Rng, s: f64) -> [f64; 3] {
    rng.point3(-s, s)
}

/// A random clamped B-spline (sometimes rational or 2D).
fn gen_bspline(rng: &mut Rng) -> BSplineIn {
    let p = 1 + rng.below(4) as usize;
    let n = p + rng.below(6) as usize;
    let rational = rng.chance(0.25);
    let two_d = rng.chance(0.1);
    let a = if rng.chance(0.5) { 0.0 } else { rng.uniform(-5.0, 5.0) };
    let len = if rng.chance(0.5) { 1.0 } else { rng.uniform(0.1, 10.0) };
    let mut u = vec![a; p + 1];
    let mut ks: Vec<f64> = (0..n - p).map(|_| a + len * rng.uniform(0.05, 0.95)).collect();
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
            let d0 = rng.uniform(-5.0, 5.0);
            CurveIn::Line(LineIn {
                p: rp(rng, 10.0),
                v: rp(rng, 3.0),
                domain: [d0, d0 + rng.uniform(0.5, 10.0)],
                scale: *rng.choose(&[1.0, 1.0, 2.0, 0.5]).unwrap_or(&1.0),
                inside_out: rng.chance(0.3),
            })
        }
        2..=5 => CurveIn::Bspline(gen_bspline(rng)),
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

/// A B-spline surface patch over `[u0, u0 + ul] x [v0, v0 + vl]` of degrees up to 3,
/// near the plane through `o` spanned by `x`, `y` (size `sz`), bumped by up to `bump`.
fn gen_surface(rng: &mut Rng, o: [f64; 3], x: [f64; 3], y: [f64; 3], sz: f64, bump: f64) -> SurfIn {
    let p = 1 + rng.below(3) as usize;
    let q = 1 + rng.below(3) as usize;
    let n = p + rng.below(2) as usize;
    let m = q + rng.below(2) as usize;
    let knots = |rng: &mut Rng, deg: usize, cnt: usize| {
        let a = if rng.chance(0.6) { 0.0 } else { rng.uniform(-2.0, 2.0) };
        let l = if rng.chance(0.6) { 1.0 } else { rng.uniform(0.5, 5.0) };
        let mut k = vec![a; deg + 1];
        let mut inner: Vec<f64> = (0..cnt - deg).map(|_| a + l * rng.uniform(0.1, 0.9)).collect();
        inner.sort_by(f64::total_cmp);
        k.extend(inner);
        k.extend(vec![a + l; deg + 1]);
        k
    };
    let u = knots(rng, p, n);
    let v = knots(rng, q, m);
    let rational = rng.chance(0.2);
    let net = (0..=n)
        .map(|i| {
            (0..=m)
                .map(|j| {
                    let s = sz * (i as f64 / n as f64 - 0.5);
                    let t = sz * (j as f64 / m as f64 - 0.5);
                    let e = rp(rng, bump);
                    let pt = [
                        o[0] + s * x[0] + t * y[0] + e[0],
                        o[1] + s * x[1] + t * y[1] + e[1],
                        o[2] + s * x[2] + t * y[2] + e[2],
                    ];
                    if rational {
                        let w = rng.uniform(0.5, 2.0);
                        [pt[0] * w, pt[1] * w, pt[2] * w, w]
                    } else {
                        [pt[0], pt[1], pt[2], NOW]
                    }
                })
                .collect()
        })
        .collect();
    SurfIn {
        oob: rng.chance(0.2),
        net,
        p,
        q,
        u,
        v,
    }
}

/// Pool indices of objects of kind `k`.
fn of_kind(objs: &[ObjIn], k: usize) -> Vec<usize> {
    objs.iter()
        .enumerate()
        .filter(|(_, o)| obj_kind(o) == k)
        .map(|(i, _)| i)
        .collect()
}

fn pick(rng: &mut Rng, v: &[usize]) -> Option<usize> {
    rng.choose(v).copied()
}

/// A unit-ish random direction.
fn dir(rng: &mut Rng) -> [f64; 3] {
    let mut d = rp(rng, 1.0);
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if l < 0.1 {
        d = [1.0, 0.0, 0.0];
    } else {
        d = [d[0] / l, d[1] / l, d[2] / l];
    }
    d
}

fn cross(a: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    [
        a[1] * c[2] - a[2] * c[1],
        a[2] * c[0] - a[0] * c[2],
        a[0] * c[1] - a[1] * c[0],
    ]
}

fn norm(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    if l < 1e-9 {
        [0.0, 0.0, 1.0]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

/// The base pool: curves, planes and B-spline surfaces, points, topology and stand-ins.
fn gen_objects(rng: &mut Rng) -> Vec<ObjIn> {
    let mut objs = Vec::new();
    for _ in 0..=rng.below(3) {
        objs.push(ObjIn::Curve(gen_curve(rng)));
    }
    objs.push(ObjIn::Plane { o: rp(rng, 5.0), n: dir(rng) });
    let (x, y) = {
        let d = dir(rng);
        let e = norm(cross(d, dir(rng)));
        (d, e)
    };
    let o = rp(rng, 5.0);
    let sz = rng.uniform(1.0, 20.0);
    let bump = rng.uniform(0.0, 2.0);
    objs.push(ObjIn::Bsurf(gen_surface(rng, o, x, y, sz, bump)));
    objs.push(ObjIn::Point(rp(rng, 10.0)));
    objs.push(ObjIn::Vertex);
    objs.push(ObjIn::Vertex);
    objs.push(ObjIn::Edge(Some(0)));
    objs.push(ObjIn::Face(of_kind(&objs, kind::PLANE).first().copied()));
    objs.push(ObjIn::Loop);
    objs.push(ObjIn::Loop);
    objs.push(ObjIn::Other);
    objs
}

fn gen_tol(rng: &mut Rng) -> f64 {
    match rng.below(8) {
        0 => USE_DEFAULT,
        2 => 1e-3,
        3 => 1e-8,
        4 => 0.0,
        5 => -1e-4,
        6 => rng.uniform(1e-7, 1e-1),
        _ => 1e-5,
    }
}

/// The natural domain and dimension of a curve object.
fn curve_info(o: &ObjIn) -> Option<(f64, f64, u64)> {
    let ObjIn::Curve(c) = o else { return None };
    let dim = match c {
        CurveIn::Bspline(bs) => bs.dim,
        CurveIn::Hermite(h) => h.dim,
        _ => 3,
    };
    let ivl = build_curve(c).ok()?.natural_interval();
    Some((ivl.min(), ivl.max(), dim))
}

/// A parameter offset (of `len` the domain length): zero, at and around the tolerance limits.
fn offset(rng: &mut Rng, len: f64) -> f64 {
    let d = *rng
        .choose(&[
            0.0, 0.0, 1e-14, 1e-13, 1e-12, 1e-11, 1e-9, 1e-8, 1e-7, 1e-6, 3e-6, 1e-5, 3e-5, 1e-4, 1e-3,
        ])
        .unwrap_or(&0.0);
    let sign = if rng.chance(0.5) { 1.0 } else { -1.0 };
    sign * d * len
}

/// `n + 1` increasing interval bounds over `[d0, d1]` (some short or zero-length intervals,
/// sometimes ends short of the curve ends).
fn gen_bounds(rng: &mut Rng, d0: f64, d1: f64) -> Vec<f64> {
    let len = d1 - d0;
    let n = 1 + rng.below(5) as usize;
    let mut fr: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
    for f in fr.iter_mut().skip(1).take(n - 1) {
        *f += rng.uniform(-0.35, 0.35) / n as f64;
    }
    let mut bounds: Vec<f64> = fr.iter().map(|f| d0 + len * f).collect();
    if rng.chance(0.15) {
        if let Some(first) = bounds.first_mut() {
            *first += len * rng.uniform(0.0, 0.2);
        }
    }
    if rng.chance(0.15) {
        if let Some(last) = bounds.last_mut() {
            *last -= len * rng.uniform(0.0, 0.2);
        }
    }
    // short and zero-length intervals
    for i in 1..bounds.len() {
        if rng.chance(0.12) {
            let tiny = *rng.choose(&[0.0, 1e-14, 1e-12, 1e-9, 1e-7, 1e-5]).unwrap_or(&0.0);
            let prev = bounds.get(i - 1).copied().unwrap_or(d0);
            if let Some(b) = bounds.get_mut(i) {
                *b = prev + tiny * len;
            }
        }
    }
    for i in 1..bounds.len() {
        let prev = bounds.get(i - 1).copied().unwrap_or(d0);
        if let Some(b) = bounds.get_mut(i) {
            if *b < prev {
                *b = prev;
            }
        }
    }
    bounds
}

/// A parameter near (or far from) the bounds.
fn gen_prm(rng: &mut Rng, bounds: &[f64], d0: f64, d1: f64) -> f64 {
    let len = d1 - d0;
    let first = bounds.first().copied().unwrap_or(d0);
    let last = bounds.last().copied().unwrap_or(d1);
    match rng.below(12) {
        0..=4 => {
            let base = rng.choose(bounds).copied().unwrap_or(first);
            base + offset(rng, len)
        }
        5..=6 => rng.uniform(first, last),
        7 => first - offset(rng, len).abs(),
        8 => last + offset(rng, len).abs(),
        9 => {
            if rng.chance(0.5) {
                first - rng.uniform(0.0, 0.5) * len
            } else {
                last + rng.uniform(0.0, 0.5) * len
            }
        }
        10 => rng.choose(bounds).copied().unwrap_or(first),
        _ => rng.uniform(d0, d1),
    }
}

/// A class / object pair for a point classification; `None` for unknown.
fn gen_class(rng: &mut Rng, kinds: &Kinds, topo: bool) -> (i32, Option<usize>) {
    let choices: &[(i32, usize)] = if topo {
        &[(102, kind::FACE), (103, kind::EDGE), (104, kind::VERTEX), (106, kind::CURVE)]
    } else {
        &[(106, kind::CURVE), (106, kind::CURVE), (107, kind::PLANE), (107, kind::BSURF)]
    };
    if rng.chance(0.1) {
        return (100, None);
    }
    let &(c, k) = rng.choose(choices).unwrap_or(&(106, kind::CURVE));
    let v = kinds.of(k);
    (c, pick(rng, &v))
}

fn gen_pc(rng: &mut Rng, kinds: &Kinds, prm: f64, topo: bool) -> PcIn {
    let (class, obj) = gen_class(rng, kinds, topo);
    PcIn {
        class,
        obj,
        t: prm,
        gap: *rng.choose(&[0.0, 1e-9, 1e-6, 1e-3, 0.1]).unwrap_or(&0.0),
        presnap: if rng.chance(0.6) { BIG } else { prm + rng.uniform(-1e-3, 1e-3) },
        tol: gen_tol(rng),
        sss: rng.chance(0.15).then(|| rp(rng, 10.0)),
    }
}

/// The setup ops of classification `t` over `bounds` on pool curve `curve`.
fn setup_cc(rng: &mut Rng, kinds: &Kinds, t: usize, curve: Option<usize>, bounds: &[f64], topo: bool, ops: &mut Vec<OpIn>) {
    let n = bounds.len().saturating_sub(1);
    ops.push(OpIn::SetSize { t, n });
    ops.push(OpIn::SetCurve { t, obj: curve, owned: false });
    if rng.chance(0.7) {
        ops.push(OpIn::SetSrcTol { t, tol: gen_tol(rng) });
    }
    for j in 0..n {
        ops.push(OpIn::IvlSet {
            t,
            j,
            a: bounds.get(j).copied().unwrap_or(0.0),
            b: bounds.get(j + 1).copied().unwrap_or(1.0),
        });
    }
    // boundary classifications (the end of interval j - 1 and the start of interval j)
    for (bi, &prm) in bounds.iter().enumerate() {
        if !rng.chance(0.6) {
            continue;
        }
        let pc = gen_pc(rng, kinds, prm, topo);
        let mut targets = Vec::new();
        if bi < n {
            targets.push((bi, 0));
        }
        if bi > 0 {
            targets.push((bi - 1, 2));
        }
        for (j, w) in targets {
            ops.push(OpIn::PcSetClass { t, j, w, class: pc.class, obj: pc.obj });
            ops.push(OpIn::PcSetGap { t, j, w, g: pc.gap });
            ops.push(OpIn::PcSetPresnap { t, j, w, v: pc.presnap });
            ops.push(OpIn::PcSetT { t, j, w, v: pc.t });
        }
    }
    // interval interiors
    for j in 0..n {
        if rng.chance(0.5) {
            let (class, obj) = match rng.below(4) {
                0 | 1 => {
                    let v = kinds.of(kind::EDGE);
                    (103, pick(rng, &v))
                }
                2 => {
                    let v = kinds.of(kind::CURVE);
                    (106, pick(rng, &v))
                }
                _ => {
                    let v = kinds.of(kind::FACE);
                    (102, pick(rng, &v))
                }
            };
            ops.push(OpIn::PcSetClass { t, j, w: 1, class, obj });
        }
    }
}

fn gen_script(rng: &mut Rng) -> Script {
    let mut objects = gen_objects(rng);
    // a third of the scripts add a real one-face B-rep and classify to its topology; with
    // edges, often along one of them (a line through two corners)
    // (edge loops only: the edge classifications of a vertex-loop face would be stand-ins)
    let face = if rng.chance(0.33) {
        (0..8)
            .map(|_| gen_face(rng))
            .find(|f| matches!(f.loops, Some(LoopsIn::Edges { .. })))
    } else {
        None
    };
    let corners: Vec<[f64; 3]> = match face.as_ref().and_then(|f| f.loops.as_ref()) {
        Some(LoopsIn::Edges { loops }) => loops.iter().flatten().copied().collect(),
        Some(LoopsIn::Vertex { at }) => vec![*at],
        Some(LoopsIn::Circles { .. }) | None => Vec::new(),
    };
    let along = corners.len() > 1 && rng.chance(0.6);
    if along {
        let i = rng.below(corners.len() as u64) as usize;
        let a = corners.get(i).copied().unwrap_or_default();
        let c = corners.get((i + 1) % corners.len()).copied().unwrap_or_default();
        objects.push(ObjIn::Curve(CurveIn::Line(LineIn {
            p: a,
            v: [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
            domain: [0.0, 1.0],
            scale: 1.0,
            inside_out: false,
        })));
    }
    let kinds = Kinds::new(&objects, face.as_ref());
    let pure = rng.chance(0.5);
    let topo = (face.is_some() && rng.chance(0.85)) || (!pure && rng.chance(0.12));
    // the classification curve: a 3D one most of the time
    let curves: Vec<(usize, (f64, f64, u64))> = objects
        .iter()
        .enumerate()
        .filter_map(|(i, o)| curve_info(o).map(|c| (i, c)))
        .filter(|(_, (a, b, _))| b - a > 1e-3)
        .collect();
    let three_d: Vec<(usize, (f64, f64, u64))> = curves.iter().filter(|(_, c)| c.2 == 3).copied().collect();
    let pool = if rng.chance(0.9) && !three_d.is_empty() { &three_d } else { &curves };
    let chosen = if along { curves.last() } else { rng.choose(pool) };
    let Some(&(ci, (d0, d1, dim))) = chosen else {
        return Script { objects, face, ops: Vec::new() };
    };
    let mut ops = Vec::new();
    let mut set_up = [false; 2];
    let mut all_bounds: Vec<Vec<f64>> = vec![Vec::new(), Vec::new()];
    let b0 = gen_bounds(rng, d0, d1);
    // the second classification: the same curve, bounds like the first or fresh
    let b1 = if rng.chance(0.5) {
        b0.iter().map(|x| x + offset(rng, d1 - d0)).collect()
    } else {
        gen_bounds(rng, d0, d1)
    };
    for (t, bounds) in [b0, b1].into_iter().enumerate() {
        if t == 1 && !rng.chance(0.6) {
            continue;
        }
        let curve = if rng.chance(0.04) { None } else { Some(ci) };
        setup_cc(rng, &kinds, t, curve, &bounds, topo, &mut ops);
        if dim == 2 && rng.chance(0.5) {
            let surfs: Vec<usize> = of_kind(&objects, kind::PLANE)
                .into_iter()
                .chain(of_kind(&objects, kind::BSURF))
                .collect();
            ops.push(OpIn::SetSurface1 { t, obj: pick(rng, &surfs) });
        }
        if rng.chance(0.1) {
            ops.push(OpIn::SetIgnoreTangency { t, b: rng.chance(0.5) });
        }
        if let Some(slot) = set_up.get_mut(t) {
            *slot = true;
        }
        if let Some(slot) = all_bounds.get_mut(t) {
            *slot = bounds;
        }
    }
    let targets: Vec<usize> = (0..2).filter(|&t| set_up.get(t).copied().unwrap_or(false)).collect();
    let n_ops = 2 + rng.below(6);
    for _ in 0..n_ops {
        let Some(&t) = rng.choose(&targets) else { break };
        let bounds = all_bounds.get(t).cloned().unwrap_or_default();
        let size = bounds.len().saturating_sub(1);
        let prm = gen_prm(rng, &bounds, d0, d1);
        let last = if rng.chance(0.7) { BIG } else { gen_prm(rng, &bounds, d0, d1) };
        let tol = gen_tol(rng);
        // half of the scripts stay on the ops that can complete without the unported callees
        let roll = if pure { rng.below(80) } else { rng.below(100) };
        ops.push(match roll {
            0..=21 => OpIn::FindInterval { t, prm, last, tol },
            22..=31 => OpIn::FindPc { t, prm, tol },
            32..=43 => OpIn::IsCoincident {
                t,
                a: prm,
                b: gen_prm(rng, &bounds, d0, d1),
                tol,
            },
            44..=69 => OpIn::Insert {
                t,
                pc: gen_pc(rng, &kinds, prm, topo),
                prm,
                last,
                force: !pure && rng.chance(0.1),
            },
            // the classification at an end of the curve (no neighbour) or anywhere
            70..=79 => {
                let at_end = pure || rng.chance(0.5);
                let (j, pos) = match (at_end, rng.chance(0.5)) {
                    (true, true) => (0, 1),
                    (true, false) => (size.saturating_sub(1), 3),
                    _ => (
                        rng.below(size as u64 + 2) as usize,
                        *rng.choose(&[1, 3, 1, 3, 2, 0, 4]).unwrap_or(&1),
                    ),
                };
                OpIn::RemovePc { t, j, pos }
            }
            80..=82 => OpIn::Merge { t, index: rng.below(size as u64 + 2) as usize },
            83..=85 => {
                // near a corner of the face (within its tolerances) or anywhere
                let p = match rng.choose(&corners) {
                    Some(c) if rng.chance(0.7) => {
                        let e = *rng.choose(&[0.0, 1e-9, 1e-6, 1e-4]).unwrap_or(&0.0);
                        [c[0] + e, c[1] - e, c[2]]
                    }
                    _ => rp(rng, 10.0),
                };
                OpIn::NearVertex { t, index: rng.below(size as u64 + 2) as usize, p }
            }
            86..=89 => OpIn::Squeeze { t },
            90..=91 => OpIn::Cleanup { t },
            92..=93 => OpIn::SetSize { t, n: rng.below(4) as usize },
            94..=95 => OpIn::IvlSet { t, j: rng.below(size as u64 + 1) as usize, a: prm, b: prm + rng.uniform(0.0, 1.0) * (d1 - d0) },
            96..=97 => OpIn::PcSetSrcTol { t, j: rng.below(size.max(1) as u64) as usize, w: rng.below(3) as usize, tol: gen_tol(rng) },
            _ => OpIn::SetSrcTol { t, tol: gen_tol(rng) },
        });
    }
    Script { objects, face, ops }
}

// ---- fixtures built in code ---------------------------------------------------------------

/// The pool of the edge cases: a line over `[0, 1]` of the given speed (0), a plane (1), an
/// edge on the line (2), a face (3), a vertex (4), a point (5), a circle (6).
fn edge_objects(scale: f64) -> Vec<ObjIn> {
    vec![
        ObjIn::Curve(CurveIn::Line(LineIn {
            p: [0.0, 0.0, 0.0],
            v: [scale, 0.0, 0.0],
            domain: [0.0, 1.0],
            scale: 1.0,
            inside_out: false,
        })),
        ObjIn::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 0.0, 1.0] },
        ObjIn::Edge(Some(0)),
        ObjIn::Face(Some(1)),
        ObjIn::Vertex,
        ObjIn::Point([scale, scale, 0.0]),
        ObjIn::Curve(CurveIn::Conic(ConicIn {
            center: [0.0, 0.0, 0.0],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            domain: [0.0, 360.0],
            rx: scale,
            ry: None,
            inside_out: false,
        })),
    ]
}

/// A classification of `bounds` on pool curve `curve` with the given tolerance.
fn edge_setup(t: usize, curve: usize, bounds: &[f64], tol: f64) -> Vec<OpIn> {
    let mut ops = vec![
        OpIn::SetSize { t, n: bounds.len() - 1 },
        OpIn::SetCurve { t, obj: Some(curve), owned: false },
        OpIn::SetSrcTol { t, tol },
    ];
    for (j, w) in bounds.windows(2).enumerate() {
        if let [a, b] = *w {
            ops.push(OpIn::IvlSet { t, j, a, b });
        }
    }
    ops
}

/// Edge cases: boundary and tolerance-limit parameters against every position, snapping from
/// off the curve ends, short and closed intervals, merges against every boundary class,
/// removal at the ends, coincidence over edge-classified interiors, empty-neighbour squeezes.
fn edge_cases() -> Vec<(String, Value)> {
    let mut out = Vec::new();
    let bounds = [0.0, 0.25, 0.75, 1.0];
    for (name, scale) in [("unit", 1.0), ("huge", 1e5), ("tiny", 1e-4)] {
        let objs = edge_objects(scale);
        let mut ops = edge_setup(0, 0, &bounds, 1e-5 * scale);
        // boundary classifications: curve at the start, surface inside, edge-less end
        ops.push(OpIn::PcSetClass { t: 0, j: 0, w: 0, class: 106, obj: Some(0) });
        ops.push(OpIn::PcSetClass { t: 0, j: 0, w: 2, class: 107, obj: Some(1) });
        ops.push(OpIn::PcSetClass { t: 0, j: 1, w: 0, class: 107, obj: Some(1) });
        ops.push(OpIn::PcSetClass { t: 0, j: 1, w: 1, class: 103, obj: Some(2) });
        ops.push(OpIn::PcSetClass { t: 0, j: 2, w: 1, class: 103, obj: Some(2) });
        ops.push(OpIn::PcSetGap { t: 0, j: 0, w: 2, g: 1e-7 });
        for tol in [USE_DEFAULT, 1e-5, 1e-8, 0.0, 1e-2] {
            for prm in [
                0.0, -1e-13, 1e-13, -1e-9, 1e-9, -1e-6, -1e-4, -0.5, 0.25, 0.25 - 1e-9, 0.25 + 1e-9,
                0.25 - 1e-6, 0.25 + 1e-6, 0.25 + 1e-4, 0.5, 0.75, 0.75 - 1e-7, 0.75 + 1e-7, 1.0 - 1e-13,
                1.0, 1.0 + 1e-13, 1.0 + 1e-9, 1.0 + 1e-6, 1.0 + 1e-4, 1.5, 100.0,
            ] {
                ops.push(OpIn::FindInterval { t: 0, prm, last: BIG, tol });
            }
        }
        // the previous-parameter rule: the last parameter closer to the start than this one
        for (prm, last) in [(1e-6, 0.0), (1e-6, 1e-7), (1e-6, 1e-5), (0.25 + 1e-6, 0.25), (0.25 + 1e-6, 0.25 + 1e-7)] {
            ops.push(OpIn::FindInterval { t: 0, prm, last, tol: 1e-5 });
        }
        for prm in [0.0, 0.3, 0.9, 1.0, 1.2] {
            ops.push(OpIn::FindPc { t: 0, prm, tol: USE_DEFAULT });
        }
        for (a, b) in [(0.0, 1.0), (0.3, 0.7), (0.25, 0.75), (0.1, 0.9), (0.75, 1.0), (0.0, 0.25), (0.5, 0.5)] {
            ops.push(OpIn::IsCoincident { t: 0, a, b, tol: 1e-5 });
        }
        out.push((format!("edge_find_{name}"), json!(Script { objects: objs, face: None, ops })));
    }
    // short, zero-length and closed intervals
    let objs = edge_objects(1.0);
    for (name, curve, b) in [
        ("short", 0, vec![0.0, 0.5, 0.5 + 1e-7, 1.0]),
        ("zero", 0, vec![0.0, 0.5, 0.5, 1.0]),
        ("closed", 6, vec![0.0, 180.0, 360.0]),
        ("closed_short", 6, vec![0.0, 1e-4, 360.0 - 1e-4, 360.0]),
    ] {
        let mut ops = edge_setup(0, curve, &b, 1e-5);
        let ps: Vec<f64> = b.iter().flat_map(|&x| [x, x + 1e-9, x - 1e-9, x + 1e-5, x - 1e-5, x + 1e-3]).collect();
        for prm in ps {
            ops.push(OpIn::FindInterval { t: 0, prm, last: BIG, tol: USE_DEFAULT });
            ops.push(OpIn::FindInterval { t: 0, prm, last: b.first().copied().unwrap_or(0.0), tol: 1e-3 });
        }
        out.push((format!("edge_find_{name}"), json!(Script { objects: objs.clone(), face: None, ops })));
    }
    // merges: every boundary class against every new class, at and next to the boundary (one
    // script per insertion: an insertion that needs InsertAt defers its script)
    let objs = edge_objects(1.0);
    let classes = [(106, Some(0)), (106, Some(6)), (107, Some(1)), (100, None)];
    for (name, old) in [("unknown", (100, None)), ("curve", (106, Some(0))), ("surface", (107, Some(1))), ("other_curve", (106, Some(6)))] {
        for (ci, &(class, obj)) in classes.iter().enumerate() {
            for (pi, prm) in [0.0, 0.25, 0.25 + 1e-7, 0.25 - 1e-7, 0.75, 1.0, 1.0 + 1e-6, 0.5].into_iter().enumerate() {
                for (gi, (gap, presnap)) in [(0.0, BIG), (1e-3, 0.3)].into_iter().enumerate() {
                    let mut ops = edge_setup(0, 0, &bounds, 1e-5);
                    for (j, w) in [(0, 0), (0, 2), (1, 0), (1, 2), (2, 0), (2, 2)] {
                        ops.push(OpIn::PcSetClass { t: 0, j, w, class: old.0, obj: old.1 });
                    }
                    ops.push(OpIn::Insert {
                        t: 0,
                        pc: PcIn { class, obj, t: prm, gap, presnap, tol: USE_DEFAULT, sss: None },
                        prm,
                        last: BIG,
                        force: false,
                    });
                    out.push((format!("edge_insert_{name}_{ci}_{pi}_{gi}"), json!(Script { objects: objs.clone(), face: None, ops })));
                }
            }
        }
    }
    // mid conflicts and the unknown-boundary tolerance rules
    for (i, (prm, class, obj)) in [(0.5, 106, Some(0)), (0.5, 106, Some(6)), (0.5, 107, Some(1)), (0.5, 100, None), (0.2, 106, Some(6)), (1.0 + 1e-3, 106, Some(0)), (0.26, 106, Some(6))]
        .into_iter()
        .enumerate()
    {
        let mut ops = edge_setup(0, 0, &bounds, 1e-5);
        ops.push(OpIn::PcSetClass { t: 0, j: 1, w: 1, class: 106, obj: Some(0) });
        ops.push(OpIn::Insert {
            t: 0,
            pc: PcIn { class, obj, t: prm, gap: 0.0, presnap: BIG, tol: USE_DEFAULT, sss: None },
            prm,
            last: BIG,
            force: i % 2 == 1,
        });
        out.push((format!("edge_insert_mid_conflict_{i}"), json!(Script { objects: objs.clone(), face: None, ops })));
    }
    // removal: ends, interior, invalid positions and indices
    for (i, (j, pos)) in [(0, 1), (2, 3), (0, 3), (2, 1), (1, 2), (1, 0), (1, 4), (3, 1), (9, 3)].into_iter().enumerate() {
        let mut ops = edge_setup(0, 0, &bounds, 1e-5);
        ops.push(OpIn::PcSetClass { t: 0, j: 0, w: 0, class: 106, obj: Some(0) });
        ops.push(OpIn::PcSetClass { t: 0, j: 2, w: 2, class: 107, obj: Some(1) });
        ops.push(OpIn::RemovePc { t: 0, j, pos });
        out.push((format!("edge_remove_{i}"), json!(Script { objects: objs.clone(), face: None, ops })));
    }
    // squeeze and cleanup of two classifications of one curve
    let others: [&[f64]; 6] = [
        &bounds,
        &[0.0, 0.25, 0.5, 0.75, 1.0],
        &[0.0, 1.0],
        &[0.0, 0.3, 0.6, 1.0],
        &[0.0, 0.25, 0.25, 0.75, 1.0],
        &[0.0, 0.25 + 1e-9, 0.75, 1.0],
    ];
    for (i, other) in others.into_iter().enumerate() {
        for (name, first) in [("same", &bounds[..]), ("zero", &[0.0, 0.25, 0.25, 0.75, 1.0][..])] {
            let mut ops = edge_setup(0, 0, first, 1e-5);
            ops.extend(edge_setup(1, 0, other, 1e-5));
            ops.push(OpIn::Squeeze { t: 0 });
            out.push((format!("edge_squeeze_{name}_{i}"), json!(Script { objects: objs.clone(), face: None, ops })));
        }
    }
    let mut ops = edge_setup(0, 0, &bounds, 1e-5);
    ops.push(OpIn::SetSize { t: 1, n: 0 });
    ops.push(OpIn::SetSize { t: 0, n: 0 });
    ops.push(OpIn::Cleanup { t: 0 });
    out.push(("edge_cleanup_empty".into(), json!(Script { objects: objs, face: None, ops })));
    out.extend(face_cases());
    out
}

/// The square face `(0,0)-(2,0)-(2,2)-(0,2)` (tolerance `tol`) of the face cases.
fn square_face(tol: f64) -> FaceIn {
    FaceIn {
        tol,
        o: [0.0, 0.0, 0.0],
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.0],
        domain: [-4.0, -4.0, 4.0, 4.0],
        surf: None,
        loops: Some(LoopsIn::Edges {
            loops: vec![vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 2.0, 0.0]]],
        }),
    }
}

/// Face cases over the real topology of [`square_face`]: a classification along its first
/// edge (pool: the line 0, face 1, loop 2, then per edge use its edge, vertex and edge use:
/// edge 3 from vertex 4 at the origin, edge 6 from vertex 7 at `(2, 0)`), whose boundaries
/// classify to the edge and its vertices. Snapping an edge boundary to a near vertex (and
/// removing the short interval it leaves), inserting a vertex onto an edge boundary and the
/// other way round, and the cleanup of edge-classified intervals.
fn face_cases() -> Vec<(String, Value)> {
    let mut out = Vec::new();
    let line = || {
        ObjIn::Curve(CurveIn::Line(LineIn {
            p: [0.0, 0.0, 0.0],
            v: [2.0, 0.0, 0.0],
            domain: [0.0, 1.0],
            scale: 1.0,
            inside_out: false,
        }))
    };
    let (edge, v0, v1) = (3, 4, 7);
    let along = |t: usize, bounds: &[f64], mid_class: i32, tol: f64| {
        let mut ops = edge_setup(t, 0, bounds, tol);
        let n = bounds.len() - 1;
        for (bi, &prm) in bounds.iter().enumerate() {
            let (class, obj) = if bi == 0 {
                (104, v0)
            } else if bi == n {
                (104, v1)
            } else {
                (mid_class, if mid_class == 104 { v0 } else { edge })
            };
            let mut ends = Vec::new();
            if bi < n {
                ends.push((bi, 0));
            }
            if bi > 0 {
                ends.push((bi - 1, 2));
            }
            for (j, w) in ends {
                ops.push(OpIn::PcSetClass { t, j, w, class, obj: Some(obj) });
                ops.push(OpIn::PcSetT { t, j, w, v: prm });
            }
        }
        for j in 0..n {
            ops.push(OpIn::PcSetClass { t, j, w: 1, class: 103, obj: Some(edge) });
        }
        ops
    };
    let bound_sets: [(&str, &[f64]); 4] = [
        ("half", &[0.0, 0.5, 1.0]),
        ("short_start", &[0.0, 1e-7, 1.0]),
        ("short_end", &[0.0, 1.0 - 1e-7, 1.0]),
        ("three", &[0.0, 0.25, 0.75, 1.0]),
    ];
    for tol in [1e-5, 1e-3] {
        for (bn, bounds) in bound_sets {
            // sm_ChangeEdgePointClassToNearVertex at every boundary, from points at, near and
            // away from both vertices
            for p in [
                [0.0, 0.0, 0.0],
                [1e-6, 0.0, 0.0],
                [1e-4, 1e-4, 0.0],
                [2.0, 0.0, 0.0],
                [2.0 - 1e-6, 0.0, 0.0],
                [1.0, 0.0, 0.0],
            ] {
                for index in 0..bounds.len() {
                    let mut ops = along(0, bounds, 103, 1e-6);
                    ops.push(OpIn::NearVertex { t: 0, index, p });
                    out.push((
                        format!("face_near_vertex_{tol}_{bn}_{index}_{}_{}", p[0], p[1]),
                        json!(Script { objects: vec![line()], face: Some(square_face(tol)), ops }),
                    ));
                }
            }
            // InsertPointClass of a vertex onto the edge boundaries and of an edge onto the
            // vertex ones, at and next to each boundary
            for (class, obj) in [(104, v0), (104, v1), (103, edge)] {
                for &prm in bounds {
                    for d in [0.0, 1e-9, 1e-4] {
                        let mut ops = along(0, bounds, 103, 1e-6);
                        let pc = PcIn {
                            class,
                            obj: Some(obj),
                            t: prm + d,
                            gap: 0.0,
                            presnap: BIG,
                            tol: 1e-6,
                            sss: None,
                        };
                        ops.push(OpIn::Insert { t: 0, pc, prm: prm + d, last: BIG, force: false });
                        out.push((
                            format!("face_insert_{tol}_{bn}_{class}_{obj}_{prm}_{d}"),
                            json!(Script { objects: vec![line()], face: Some(square_face(tol)), ops }),
                        ));
                    }
                }
            }
            // CleanupAndValidate of edge-classified intervals against the same and other
            // boundaries
            for (on, other) in bound_sets {
                if other.len() < bounds.len() {
                    continue;
                }
                let mut ops = along(0, bounds, 103, 1e-6);
                ops.extend(along(1, other, 103, 1e-6));
                ops.push(OpIn::Cleanup { t: 0 });
                out.push((
                    format!("face_cleanup_{tol}_{bn}_{on}"),
                    json!(Script { objects: vec![line()], face: Some(square_face(tol)), ops }),
                ));
            }
        }
    }
    out
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "intersect.curve_class_p3"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        for _ in 0..64 {
            let s = gen_script(rng);
            if keeps_contract(&s) {
                return serde_json::to_value(s).ok();
            }
        }
        None
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut cases = default_cases(self, &ctx)?;
        for (name, inputs) in edge_cases() {
            cases.push(Case {
                unit: self.id().into(),
                name,
                source: CaseSource::Inline,
                inputs,
            });
        }
        Ok(cases)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcore::geom::tol::scaled_zero_of_curve;
    use solidcore::intersect::curve_class::p1::xsect_tol_2d_or_3d_for_classify_pair;

    /// The share of generated scripts that are not deferred.
    #[test]
    fn generated_scripts_are_mostly_comparable() {
        let mut rng = Rng::new(11);
        let (mut total, mut deferred) = (0, 0);
        for _ in 0..300 {
            let Some(v) = Runner.generate(&mut rng) else {
                continue;
            };
            let s: Script = serde_json::from_value(v).unwrap();
            total += 1;
            if matches!(rust_run(&s), Err(Fail::Deferred(_))) {
                deferred += 1;
            }
        }
        assert!(total > 250, "{total}");
        assert!(deferred * 5 < total * 4, "{deferred} of {total} deferred");
    }

    fn gen_script(n: usize) -> Script {
        let mut rng = Rng::new(CaseContext::seed_for("intersect.curve_class_p3", n));
        serde_json::from_value(Runner.generate(&mut rng).unwrap()).unwrap()
    }

    /// A parameter strictly inside an interval but within `SM_EFF_ZERO_PARAM` of one of
    /// its ends, which upstream's `FindInterval` snaps to that end.
    #[derive(Debug)]
    struct InsideSnap {
        op: usize,
        interval: usize,
        at_start: bool,
        end_param: f64,
        dist_3d: f64,
        pair_tol: f64,
        scaled_zero: f64,
    }

    /// The [`InsideSnap`]s of the `FindInterval` and `Insert` ops of `s`, measured on the
    /// state each op runs on.
    fn inside_snaps(s: &Script) -> Vec<InsideSnap> {
        let mut found = Vec::new();
        let mut n_op = 0;
        let _ = rust_run_inspected(s, &mut |k, pool, ccs, x| {
            let here = n_op;
            n_op += 1;
            let (t, prm, tol) = match x {
                OpIn::FindInterval { t, prm, tol, .. } => (*t, *prm, zone_tol3d(k, *tol)),
                OpIn::Insert { t, pc, prm, .. } => {
                    // a failure here would leave no snap to find: the callers' empty
                    // lists would then pass without testing anything
                    let pc = build_pc(k, pool, pc).unwrap();
                    let tol = pc.obj_zone_tol_3d(k, pool).unwrap();
                    (*t, *prm, tol)
                }
                _ => return,
            };
            let cc = &ccs[t];
            let Some(curve) = cc.curve().and_then(|c| pool.curve(c)) else { return };
            let surface1 = cc.surface1().and_then(|s| pool.surface(s));
            let ezp = eff_zero_param();
            let size = cc.size();
            for (i, ivl) in cc.intervals().iter().enumerate() {
                let (lo, hi) = (ivl.min(), ivl.max());
                let is_last = if i + 1 == size { 1.0 } else { 0.0 };
                if prm > hi + ezp * is_last {
                    continue;
                }
                if !(prm > lo && prm < hi) {
                    break;
                }
                let near_end = prm > hi - ezp;
                let near_start = prm >= lo - ezp && prm < lo + ezp;
                for (start, near, end_t, end_pc) in
                    [(false, near_end, hi, &ivl.end), (true, near_start, lo, &ivl.start)]
                {
                    if !near {
                        continue;
                    }
                    let Ok(end_tol) = end_pc.obj_zone_tol_3d(k, pool) else { continue };
                    let pair = xsect_tol_2d_or_3d_for_classify_pair(
                        k, curve, surface1, prm, tol, end_t, end_tol,
                    )
                    .unwrap();
                    let d = curve
                        .evaluate_point(k, prm)
                        .unwrap()
                        .distance(curve.evaluate_point(k, end_t).unwrap());
                    found.push(InsideSnap {
                        op: here,
                        interval: i,
                        at_start: start,
                        end_param: end_t,
                        dist_3d: d,
                        pair_tol: pair,
                        scaled_zero: scaled_zero_of_curve(k, curve).unwrap(),
                    });
                }
                break;
            }
        });
        found
    }

    /// #18342: in generated script 309, op 60 looks up a parameter 2.11e-9 in 3D before
    /// the end of interval 0: at least the classification's pair tolerance (0 here: the
    /// script's zone tolerances are 0) and more than the curve's scaled zero (6.7e-12).
    /// `FindInterval` no longer snaps it to the end. Op 61's parameter, 2.1e-14 from an
    /// end (below the 2e-5 pair tolerance), is still snapped.
    #[test]
    fn gen0309_a_point_distinct_in_3d_from_the_end_is_not_snapped() {
        let snaps = inside_snaps(&gen_script(309));
        assert_eq!(snaps.len(), 2, "{snaps:?}");
        let (kept, snapped) = (&snaps[0], &snaps[1]);
        assert_eq!((kept.op, kept.interval, kept.at_start), (60, 0, false));
        assert!(kept.pair_tol <= 2.1e-9, "{kept:?}");
        assert!(kept.dist_3d >= kept.pair_tol && kept.dist_3d > kept.scaled_zero, "{kept:?}");
        assert!((2.1e-9..2.2e-9).contains(&kept.dist_3d), "{kept:?}");
        assert_eq!(snapped.op, 61);
        assert!(snapped.dist_3d < snapped.pair_tol, "{snapped:?}");
    }

    /// #18342: in generated script 1932, op 9 inserts vertex 6 at a parameter 2.81e-7 in
    /// 3D after the start of interval 0: at least the pair tolerance (0) and more than
    /// the curve's scaled zero (3.3e-10), so it is no longer merged into the start. The
    /// insert is declined (status 0, nothing inserted). The same insert with the
    /// parameter moved to just outside the snap band, where upstream never snaps either,
    /// gives the identical outcome and classification.
    #[test]
    fn gen1932_an_insert_distinct_in_3d_from_the_start_is_declined_as_outside_the_band() {
        let s = gen_script(1932);
        let snaps = inside_snaps(&s);
        assert_eq!(snaps.len(), 1, "{snaps:?}");
        let near = &snaps[0];
        assert_eq!((near.op, near.interval, near.at_start), (9, 0, true));
        assert!(near.dist_3d >= near.pair_tol && near.dist_3d > near.scaled_zero, "{near:?}");
        assert!((2.8e-7..2.82e-7).contains(&near.dist_3d), "{near:?}");
        let mut upto = s.clone();
        upto.ops.truncate(near.op + 1);
        let mut moved = upto.clone();
        let Some(OpIn::Insert { prm, .. }) = moved.ops.get_mut(near.op) else {
            panic!("op {} is not an insert", near.op)
        };
        *prm = near.end_param + eff_zero_param();
        assert!(inside_snaps(&moved).is_empty());
        let mut before = s.clone();
        before.ops.truncate(near.op);
        let at = rust_run(&before).ok().unwrap().len();
        let (a, b) = (rust_run(&upto).ok().unwrap(), rust_run(&moved).ok().unwrap());
        assert_eq!(a, b);
        // the op's code, its status (0) and whether the insert was made: it was not
        assert_eq!(&a[at + 1..at + 3], &[0.0, 0.0]);
    }

    /// The state after the ops of a hand-built script on a line `[0,1]` with two bare
    /// vertices (objects 1 and 2), whose interval 0 ends at `split` at vertex 1 (gap 0,
    /// pre-snap `split`), with a second interval `[split, 1]` when `split < 1`, after
    /// inserting vertex 2 at `split` (gap 0, pre-snap `split`, `sss` its surf/surf/surf
    /// point): classification 0 and the two vertices' points.
    fn tied_vertex_merge(split: f64, sss: Option<[f64; 3]>) -> (CurveClassification<H>, [Vec3; 2]) {
        let vertex = |obj: usize| PcIn {
            class: 104,
            obj: Some(obj),
            t: split,
            gap: 0.0,
            presnap: split,
            tol: USE_DEFAULT,
            sss: None,
        };
        let mut ops = vec![
            OpIn::SetCurve { t: 0, obj: Some(0), owned: false },
            OpIn::SetSize { t: 0, n: if split < 1.0 { 2 } else { 1 } },
            OpIn::IvlSet { t: 0, j: 0, a: 0.0, b: split },
            OpIn::PcSetClass { t: 0, j: 0, w: 2, class: 104, obj: Some(1) },
            OpIn::PcSetT { t: 0, j: 0, w: 2, v: split },
            OpIn::PcSetGap { t: 0, j: 0, w: 2, g: 0.0 },
            OpIn::PcSetPresnap { t: 0, j: 0, w: 2, v: split },
        ];
        if split < 1.0 {
            ops.push(OpIn::IvlSet { t: 0, j: 1, a: split, b: 1.0 });
        }
        ops.push(OpIn::Insert {
            t: 0,
            pc: PcIn { sss, ..vertex(2) },
            prm: split,
            last: BIG,
            force: false,
        });
        // the op whose inspection reads the state the insert left
        ops.push(OpIn::FindPc { t: 0, prm: 0.0, tol: USE_DEFAULT });
        let s = Script {
            objects: vec![
                ObjIn::Curve(CurveIn::Line(LineIn {
                    p: [0.0; 3],
                    v: [1.0, 0.0, 0.0],
                    domain: [0.0, 1.0],
                    scale: 1.0,
                    inside_out: false,
                })),
                ObjIn::Vertex,
                ObjIn::Vertex,
            ],
            face: None,
            ops,
        };
        let n = s.ops.len();
        let mut n_op = 0;
        let mut after = None;
        let out = rust_run_inspected(&s, &mut |_, pool, ccs, _| {
            n_op += 1;
            if n_op == n {
                let p = |i| pool.bare.vertex_point(i).unwrap();
                after = Some((ccs[0].clone(), [p(1), p(2)]));
            }
        });
        assert!(out.is_ok(), "the script failed");
        after.unwrap()
    }

    /// #18342 r4 B1 (a): an exact tie (both gaps 0) of vertex 2 merged into the end held
    /// by vertex 1, the input carrying a surf/surf/surf point. As upstream, `Combine` keeps
    /// vertex 1 (`This`), copies the point onto the boundary and moves vertex 1 there.
    #[test]
    fn a_tied_vertex_merge_keeps_the_surf_surf_surf_point() {
        let (cc, [v1, v2]) = tied_vertex_merge(1.0, Some([5.0, 6.0, 7.0]));
        assert_eq!(cc.size(), 1);
        let end = cc.at(0).unwrap().end;
        assert_eq!(end.point_class(), PointClassType::Vertex);
        assert_eq!(end.object().map(|h| h.0), Some(1));
        assert!(end.sss_point_flag());
        assert_eq!(end.sss_point(), Vec3::new(5.0, 6.0, 7.0));
        assert_eq!(v1, Vec3::new(5.0, 6.0, 7.0));
        assert_eq!(v2, Vec3::new(0.0, 0.0, 0.0));
    }

    /// #18342 r4 B1 (b): the same tie at an interior boundary whose neighbour start is
    /// still unknown. As upstream, the neighbour is merged and takes vertex 2 at 0.5; the
    /// end of interval 0 keeps vertex 1.
    #[test]
    fn a_tied_vertex_merge_still_merges_an_unknown_neighbour() {
        let (cc, _) = tied_vertex_merge(0.5, None);
        assert_eq!(cc.size(), 2);
        let end = cc.at(0).unwrap().end;
        assert_eq!(end.point_class(), PointClassType::Vertex);
        assert_eq!(end.object().map(|h| h.0), Some(1));
        let start = cc.at(1).unwrap().start;
        assert_eq!(start.point_class(), PointClassType::Vertex);
        assert_eq!(start.object().map(|h| h.0), Some(2));
        assert_eq!(start.t_param(), 0.5);
    }
}
