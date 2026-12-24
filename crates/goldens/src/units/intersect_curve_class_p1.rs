// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `intersect.curve_class_p1`: `SmCurveInterval`, the part-1 members of
//! `SmCurveClassification`, `SmTouchData`'s touch-list helpers, the classification overloads
//! of `SmTol` and the static helpers of `SmCurveClass.cpp`.
//!
//! Ported from upstream `source/SMLib/src/SmCurveClass.cpp`; checked against its golden.
//! Rust: `solidcore::intersect::curve_class`.
//!
//! A case is a script: a pool of `objects` (curves as in unit `curve.curve_p6` plus real
//! `SmEllipse` / `SmCircle`, planes, B-spline surfaces, points, vertex, edge and face objects,
//! loop and "other" stand-ins) and `ops` on two default classifications `cc[0]`, `cc[1]`. The
//! Rust side produces a flat record (per op: code, status, outputs, state of the target
//! classification), reported as the `out` values. A Rust error maps to
//! its `SmStatus` (`InvalidInput` 1007, `-1` for one upstream cannot return); an `Unported`
//! error anywhere defers the case.
//!
//! A few generated scripts (and none of the fixtures) add a real one-face B-rep (`face`, as in
//! unit `intersect.curve_class_p4`: `heal_face_props::rust_brep` plus its down face use's
//! side) whose face, loops,
//! edges, vertices and edge uses follow the objects in the pool: a classification along a line
//! through two of its corners, its interiors on its edges and its ends on its vertices, for
//! `sm_MakeConsistentClassifications` (`SmEdge::GetVertex`, `SmVertex::GetEdges`, the edge
//! drops) over the ported topology.
//!
//! Without that B-rep, the pool's vertex, edge and face stand-ins are B-rep records
//! ([`BareTopology`]), so their zone tolerances and the edge curve / face surface of
//! `ComputePointParameters` are the ported topology members.
//!
//! `sm_SetXSectEdgeThroughPoint` and `sm_GetCCIGeometry` run on the edge's B-rep record
//! (an edited edge curve is written back to the pool curve the edge shares).
//!
//! `sm_ComputeFacePointClass` runs on the face's B-rep record; the record holds the status and the whole
//! point classification (object, face, deviation, parameters). On the one-face B-rep the points sit
//! on the corners, edges and interior, lifted off the surface, and strays, so the classes are
//! vertex, edge, face and outside. On a bare face (a surface, no loops, an empty UV domain) the
//! point solve finds nothing and it ends in `SM_ERR` with the default record, so those
//! cases check the status, not a classification; so do points too far from the one-face
//! B-rep's surface.
//!
//! Generated scripts keep the input contract upstream defines ([`keeps_contract`]: indices in
//! range, objects of the kinds an op takes, no member of a stand-in object, ...); the
//! generator redraws the others.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::{json, Value};

use solidcore::curve::curve::p2::{Curve, CurveKind};
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::{BoundedLineOptions, Line};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::solution_array::{ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType};
use solidcore::geom::tol::{zone_tol3d, ScaledZero};
use solidcore::geom::vector3d::Vec3;
use solidcore::intersect::curve_class::{
    self as cc_mod, ApplyPointSolutionInput, CrvDirOnFaceType, CurveClassification,
    CurveInterval, TouchData, CURVE_CLASSIFICATION_TYPE_STRING,
};
use solidcore::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use solidcore::kernel::Kernel;
use solidcore::math::Point2;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::nurbs::srf_basic::Surface as NurbSurface;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::surface::volume::Volume;
use solidcore::topology::edge as topo_edge;
use solidcore::topology::face::p2 as topo_face;
use solidcore::topology::vertex as topo_vertex;
use solidcore::topology::{Brep, Edge, Face, Vertex, VertexId};
use solidcore::{EntityRef, SolidError};

use super::intersect_curve_class_p4::{face_keeps_contract, face_brep, gen_face, topology_entities, topology_kinds};
use crate::units::heal_face_props::{self as hfp, FaceIn, LoopsIn};

use crate::case::{CaseContext, CaseSource};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// The pool object kinds of a script record.
pub(crate) mod kind {
    pub(crate) const CURVE: usize = 0;
    pub(crate) const PLANE: usize = 1;
    pub(crate) const BSURF: usize = 2;
    pub(crate) const POINT: usize = 3;
    pub(crate) const VERTEX: usize = 4;
    pub(crate) const EDGE: usize = 5;
    pub(crate) const FACE: usize = 6;
    pub(crate) const LOOP: usize = 7;
    pub(crate) const OTHER: usize = 8;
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
    pub const SUB_INTERVAL: usize = 30;
    pub const CLASSIFY_CRV_LOC: usize = 31;
    pub const SET_PC_PARAMS: usize = 32;
    pub const SQUEEZE_END: usize = 33;
    pub const IS_REFERENCED: usize = 34;
    pub const MAKE_CONSISTENT: usize = 35;
    pub const TYPE: usize = 36;
    pub const SRC_TOL: usize = 37;
    pub const IVL_TOLS: usize = 38;
    pub const OBJ_DIM: usize = 39;
    pub const XSECT_CURVE: usize = 40;
    pub const APPLY: usize = 41;
    pub const ANGLE: usize = 42;
    pub const CULL: usize = 43;
    pub const TOL_PAIR: usize = 44;
    pub const GAPS: usize = 45;
    pub const TOUCH_CONNECTED: usize = 46;
    pub const TOUCH_WINDING: usize = 47;
    pub const EDGE_THROUGH: usize = 48;
    pub const CCI_GEOMETRY: usize = 49;
    pub const FACE_POINT_CLASS: usize = 50;
}

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `intersect.curve_class_p1` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

pub(crate) const NOZ: f64 = f64::MAX;
pub(crate) const NOW: f64 = -f64::MAX;
/// `SM_USE_DEFAULT`.
pub(crate) const USE_DEFAULT: f64 = 9876543.21;
/// `SM_BIG_DOUBLE`.
pub(crate) const BIG: f64 = 1.0e20;

// ---- inputs -----------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) struct BSplineIn {
    pub(crate) dim: u64,
    pub(crate) oob: bool,
    pub(crate) cpts: Vec<[f64; 4]>,
    pub(crate) p: usize,
    pub(crate) u: Vec<f64>,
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
pub(crate) struct HermiteIn {
    pub(crate) dim: u64,
    pub(crate) p1: [f64; 3],
    pub(crate) d1: [f64; 3],
    pub(crate) p2: [f64; 3],
    pub(crate) d2: [f64; 3],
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
pub(crate) struct LineIn {
    pub(crate) p: [f64; 3],
    pub(crate) v: [f64; 3],
    pub(crate) domain: [f64; 2],
    pub(crate) scale: f64,
    pub(crate) inside_out: bool,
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
pub(crate) struct ConicIn {
    pub(crate) center: [f64; 3],
    pub(crate) x: [f64; 3],
    pub(crate) y: [f64; 3],
    pub(crate) domain: [f64; 2],
    pub(crate) rx: f64,
    pub(crate) ry: Option<f64>,
    pub(crate) inside_out: bool,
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
pub(crate) enum CurveIn {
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
pub(crate) struct SurfIn {
    pub(crate) oob: bool,
    /// Keep the knots exactly as given: the shim writes them back over the NURB after
    /// `SmBSplineSurface(gw_SURFACE*, FALSE, ..)` has fixed them up (`sm_FixupKnotVector`);
    /// Rust builds the surface over a borrowed NURB, whose knots stay as they are. Only
    /// this unit's shim reads it (the flag slot of the block carries `2`); omitted when
    /// false, so existing case identities are unchanged.
    pub(crate) raw_knots: bool,
    pub(crate) net: Vec<Vec<[f64; 4]>>,
    pub(crate) p: usize,
    pub(crate) q: usize,
    pub(crate) u: Vec<f64>,
    pub(crate) v: Vec<f64>,
}

impl ::serde::Serialize for SurfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SurfIn", 6 + usize::from(!is_false(&self.raw_knots)))?;
        __state.serialize_field("oob", &self.oob)?;
        if !is_false(&self.raw_knots) {
            __state.serialize_field("raw_knots", &self.raw_knots)?;
        }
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
        const __FIELDS: &[&str] = &["oob", "raw_knots", "net", "p", "q", "u", "v"];
        let mut oob = None;
        let mut raw_knots = None;
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct SurfIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "raw_knots" => ::serde::de::set(&mut raw_knots, "raw_knots", __value)?,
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
            raw_knots: raw_knots.unwrap_or_default(),
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["oob", "raw_knots", "net", "p", "q", "u", "v"]))
    }
}

#[derive(Debug, Clone)]
pub(crate) enum ObjIn {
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

/// A touch: `connected_to loop_dir loop_index param pt_index pt_classify`.
#[derive(Debug, Clone, Copy)]
struct TouchIn {
    c: Option<usize>,
    dir: i32,
    li: u64,
    prm: f64,
    pi: u64,
    pc: Option<usize>,
}

impl ::serde::Serialize for TouchIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("TouchIn", 6)?;
        __state.serialize_field("c", &self.c)?;
        __state.serialize_field("dir", &self.dir)?;
        __state.serialize_field("li", &self.li)?;
        __state.serialize_field("prm", &self.prm)?;
        __state.serialize_field("pi", &self.pi)?;
        __state.serialize_field("pc", &self.pc)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for TouchIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["c", "dir", "li", "prm", "pi", "pc"];
        let mut c = None;
        let mut dir = None;
        let mut li = None;
        let mut prm = None;
        let mut pi = None;
        let mut pc = None;
        for __entry in ::serde::de::fields(__content, "struct TouchIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "c" => ::serde::de::set(&mut c, "c", __value)?,
                "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                "li" => ::serde::de::set(&mut li, "li", __value)?,
                "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                "pi" => ::serde::de::set(&mut pi, "pi", __value)?,
                "pc" => ::serde::de::set(&mut pc, "pc", __value)?,
                _ => {}
            }
        }
        Ok(TouchIn {
            c: ::serde::de::required(c, "c")?,
            dir: ::serde::de::required(dir, "dir")?,
            li: ::serde::de::required(li, "li")?,
            prm: ::serde::de::required(prm, "prm")?,
            pi: ::serde::de::required(pi, "pi")?,
            pc: ::serde::de::required(pc, "pc")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["c", "dir", "li", "prm", "pi", "pc"]))
    }
}

/// A solution of `sm_CullOrRefineCCIIn3d`: `type s0 s1 e0 e1 value`.
#[derive(Debug, Clone, Copy)]
struct SolIn {
    ty: usize,
    s: [f64; 2],
    e: [f64; 2],
    value: f64,
}

impl ::serde::Serialize for SolIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SolIn", 4)?;
        __state.serialize_field("ty", &self.ty)?;
        __state.serialize_field("s", &self.s)?;
        __state.serialize_field("e", &self.e)?;
        __state.serialize_field("value", &self.value)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SolIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ty", "s", "e", "value"];
        let mut ty = None;
        let mut s = None;
        let mut e = None;
        let mut value = None;
        for __entry in ::serde::de::fields(__content, "struct SolIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ty" => ::serde::de::set(&mut ty, "ty", __value)?,
                "s" => ::serde::de::set(&mut s, "s", __value)?,
                "e" => ::serde::de::set(&mut e, "e", __value)?,
                "value" => ::serde::de::set(&mut value, "value", __value)?,
                _ => {}
            }
        }
        Ok(SolIn {
            ty: ::serde::de::required(ty, "ty")?,
            s: ::serde::de::required(s, "s")?,
            e: ::serde::de::required(e, "e")?,
            value: ::serde::de::required(value, "value")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ty", "s", "e", "value"]))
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
    SubInterval { t: usize, j: usize },
    ClassifyCrvLoc { t: usize, j: usize, w: usize, prm: f64 },
    SetPcParams { t: usize, mids: bool },
    SqueezeEnd { t: usize, j: usize },
    IsReferenced { t: usize, obj: Option<usize> },
    MakeConsistent { t: usize },
    Type { t: usize, types: Vec<i64> },
    SrcTol { t: usize },
    IvlTols { t: usize, j: usize },
    ObjDim { t: usize, obj: Option<usize> },
    XsectCurve {
        t: usize,
        c: Option<usize>,
        tol: f64,
        uvc: Vec<Option<usize>>,
        srf: Vec<Option<usize>>,
        uv: Vec<[f64; 2]>,
        prm: f64,
        dev: f64,
        p: [f64; 3],
    },
    Apply {
        t: usize,
        use_cc: bool,
        edge: Option<usize>,
        emate: Option<usize>,
        srf: [Option<usize>; 4],
        uv: [[f64; 2]; 4],
        sol: [f64; 3],
        sss: [f64; 3],
    },
    Angle { t: usize, c1: Option<usize>, t1: f64, c2: Option<usize>, t2: f64, dev: f64 },
    Cull {
        t: usize,
        s: Option<usize>,
        uvc: Option<usize>,
        ivl1: [f64; 2],
        c2: Option<usize>,
        ivl2: [f64; 2],
        tol: f64,
        sols: Vec<SolIn>,
    },
    TolPair { t: usize, c: Option<usize>, s: Option<usize>, p1: f64, tol1: f64, p2: f64, tol2: f64 },
    Gaps {
        t: usize,
        cp: [f64; 3],
        ep: [f64; 3],
        sol: [f64; 2],
        pairs: Vec<(Option<usize>, Option<usize>)>,
        count: usize,
    },
    TouchConnected { t: usize, c: Option<usize>, touches: Vec<TouchIn> },
    TouchWinding { t: usize, touches: Vec<TouchIn> },
    EdgeThrough { t: usize, e: Option<usize>, p: [f64; 3], srf: [Option<usize>; 2], uv: [[f64; 2]; 2], prm: f64 },
    CciGeometry { t: usize, e: Option<usize> },
    FacePointClass { t: usize, f: Option<usize>, p: [f64; 3], tol: f64 },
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
            OpIn::SubInterval { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"sub_interval")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::ClassifyCrvLoc { t, j, w, prm } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"classify_crv_loc")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.serialize_field("w", w)?;
                __state.serialize_field("prm", prm)?;
                __state.end()
            }
            OpIn::SetPcParams { t, mids } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"set_pc_params")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("mids", mids)?;
                __state.end()
            }
            OpIn::SqueezeEnd { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"squeeze_end")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::IsReferenced { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"is_referenced")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::MakeConsistent { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"make_consistent")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Type { t, types } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"type")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("types", types)?;
                __state.end()
            }
            OpIn::SrcTol { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"src_tol")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::IvlTols { t, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"ivl_tols")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            OpIn::ObjDim { t, obj } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"obj_dim")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("obj", obj)?;
                __state.end()
            }
            OpIn::XsectCurve { t, c, tol, uvc, srf, uv, prm, dev, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 10)?;
                __state.serialize_field("op", &"xsect_curve")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("uvc", uvc)?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("prm", prm)?;
                __state.serialize_field("dev", dev)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Apply { t, use_cc, edge, emate, srf, uv, sol, sss } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 9)?;
                __state.serialize_field("op", &"apply")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("use_cc", use_cc)?;
                __state.serialize_field("edge", edge)?;
                __state.serialize_field("emate", emate)?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("sol", sol)?;
                __state.serialize_field("sss", sss)?;
                __state.end()
            }
            OpIn::Angle { t, c1, t1, c2, t2, dev } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"angle")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("c1", c1)?;
                __state.serialize_field("t1", t1)?;
                __state.serialize_field("c2", c2)?;
                __state.serialize_field("t2", t2)?;
                __state.serialize_field("dev", dev)?;
                __state.end()
            }
            OpIn::Cull { t, s, uvc, ivl1, c2, ivl2, tol, sols } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 9)?;
                __state.serialize_field("op", &"cull")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("s", s)?;
                __state.serialize_field("uvc", uvc)?;
                __state.serialize_field("ivl1", ivl1)?;
                __state.serialize_field("c2", c2)?;
                __state.serialize_field("ivl2", ivl2)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("sols", sols)?;
                __state.end()
            }
            OpIn::TolPair { t, c, s, p1, tol1, p2, tol2 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 8)?;
                __state.serialize_field("op", &"tol_pair")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("s", s)?;
                __state.serialize_field("p1", p1)?;
                __state.serialize_field("tol1", tol1)?;
                __state.serialize_field("p2", p2)?;
                __state.serialize_field("tol2", tol2)?;
                __state.end()
            }
            OpIn::Gaps { t, cp, ep, sol, pairs, count } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"gaps")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("cp", cp)?;
                __state.serialize_field("ep", ep)?;
                __state.serialize_field("sol", sol)?;
                __state.serialize_field("pairs", pairs)?;
                __state.serialize_field("count", count)?;
                __state.end()
            }
            OpIn::TouchConnected { t, c, touches } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"touch_connected")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("touches", touches)?;
                __state.end()
            }
            OpIn::TouchWinding { t, touches } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"touch_winding")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("touches", touches)?;
                __state.end()
            }
            OpIn::EdgeThrough { t, e, p, srf, uv, prm } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"edge_through")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("prm", prm)?;
                __state.end()
            }
            OpIn::CciGeometry { t, e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"cci_geometry")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            OpIn::FacePointClass { t, f, p, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"face_point_class")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["set_size", "remove_at", "ivl_set", "ivl_set_min", "ivl_set_max", "ivl_reset", "ivl_assign", "ivl_new", "pc_set_class", "pc_set_t", "pc_set_uv", "pc_set_gap", "pc_set_sss", "pc_set_presnap", "pc_set_src_tol", "set_curve", "set_surface1", "set_surface2", "set_face", "set_intersect_data", "set_is_curve_current", "set_ignore_tangency", "set_is_curve_owned", "set_ok_to_set_tol", "set_fillet_data", "set_tgt_loops_only", "add_tgt_loop", "set_src_tol", "set_uv_curve1", "set_uv_curve2", "sub_interval", "classify_crv_loc", "set_pc_params", "squeeze_end", "is_referenced", "make_consistent", "type", "src_tol", "ivl_tols", "obj_dim", "xsect_curve", "apply", "angle", "cull", "tol_pair", "gaps", "touch_connected", "touch_winding", "edge_through", "cci_geometry", "face_point_class"];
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
            "sub_interval" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SubInterval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SubInterval {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "classify_crv_loc" => {
                const __FIELDS: &[&str] = &["t", "j", "w", "prm"];
                let mut t = None;
                let mut j = None;
                let mut w = None;
                let mut prm = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ClassifyCrvLoc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ClassifyCrvLoc {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                    w: ::serde::de::required(w, "w")?,
                    prm: ::serde::de::required(prm, "prm")?,
                })
            }
            "set_pc_params" => {
                const __FIELDS: &[&str] = &["t", "mids"];
                let mut t = None;
                let mut mids = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SetPcParams", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "mids" => ::serde::de::set(&mut mids, "mids", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SetPcParams {
                    t: ::serde::de::required(t, "t")?,
                    mids: ::serde::de::required(mids, "mids")?,
                })
            }
            "squeeze_end" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SqueezeEnd", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SqueezeEnd {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "is_referenced" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IsReferenced", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IsReferenced {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "make_consistent" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::MakeConsistent", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::MakeConsistent {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "type" => {
                const __FIELDS: &[&str] = &["t", "types"];
                let mut t = None;
                let mut types = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Type", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Type {
                    t: ::serde::de::required(t, "t")?,
                    types: ::serde::de::required(types, "types")?,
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
            "ivl_tols" => {
                const __FIELDS: &[&str] = &["t", "j"];
                let mut t = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IvlTols", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IvlTols {
                    t: ::serde::de::required(t, "t")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "obj_dim" => {
                const __FIELDS: &[&str] = &["t", "obj"];
                let mut t = None;
                let mut obj = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ObjDim", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ObjDim {
                    t: ::serde::de::required(t, "t")?,
                    obj: ::serde::de::required(obj, "obj")?,
                })
            }
            "xsect_curve" => {
                const __FIELDS: &[&str] = &["t", "c", "tol", "uvc", "srf", "uv", "prm", "dev", "p"];
                let mut t = None;
                let mut c = None;
                let mut tol = None;
                let mut uvc = None;
                let mut srf = None;
                let mut uv = None;
                let mut prm = None;
                let mut dev = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::XsectCurve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "uvc" => ::serde::de::set(&mut uvc, "uvc", __value)?,
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        "dev" => ::serde::de::set(&mut dev, "dev", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::XsectCurve {
                    t: ::serde::de::required(t, "t")?,
                    c: ::serde::de::required(c, "c")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    uvc: ::serde::de::required(uvc, "uvc")?,
                    srf: ::serde::de::required(srf, "srf")?,
                    uv: ::serde::de::required(uv, "uv")?,
                    prm: ::serde::de::required(prm, "prm")?,
                    dev: ::serde::de::required(dev, "dev")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "apply" => {
                const __FIELDS: &[&str] = &["t", "use_cc", "edge", "emate", "srf", "uv", "sol", "sss"];
                let mut t = None;
                let mut use_cc = None;
                let mut edge = None;
                let mut emate = None;
                let mut srf = None;
                let mut uv = None;
                let mut sol = None;
                let mut sss = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Apply", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "use_cc" => ::serde::de::set(&mut use_cc, "use_cc", __value)?,
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        "emate" => ::serde::de::set(&mut emate, "emate", __value)?,
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "sol" => ::serde::de::set(&mut sol, "sol", __value)?,
                        "sss" => ::serde::de::set(&mut sss, "sss", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Apply {
                    t: ::serde::de::required(t, "t")?,
                    use_cc: ::serde::de::required(use_cc, "use_cc")?,
                    edge: ::serde::de::required(edge, "edge")?,
                    emate: ::serde::de::required(emate, "emate")?,
                    srf: ::serde::de::required(srf, "srf")?,
                    uv: ::serde::de::required(uv, "uv")?,
                    sol: ::serde::de::required(sol, "sol")?,
                    sss: ::serde::de::required(sss, "sss")?,
                })
            }
            "angle" => {
                const __FIELDS: &[&str] = &["t", "c1", "t1", "c2", "t2", "dev"];
                let mut t = None;
                let mut c1 = None;
                let mut t1 = None;
                let mut c2 = None;
                let mut t2 = None;
                let mut dev = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Angle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "c1" => ::serde::de::set(&mut c1, "c1", __value)?,
                        "t1" => ::serde::de::set(&mut t1, "t1", __value)?,
                        "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                        "t2" => ::serde::de::set(&mut t2, "t2", __value)?,
                        "dev" => ::serde::de::set(&mut dev, "dev", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Angle {
                    t: ::serde::de::required(t, "t")?,
                    c1: ::serde::de::required(c1, "c1")?,
                    t1: ::serde::de::required(t1, "t1")?,
                    c2: ::serde::de::required(c2, "c2")?,
                    t2: ::serde::de::required(t2, "t2")?,
                    dev: ::serde::de::required(dev, "dev")?,
                })
            }
            "cull" => {
                const __FIELDS: &[&str] = &["t", "s", "uvc", "ivl1", "c2", "ivl2", "tol", "sols"];
                let mut t = None;
                let mut s = None;
                let mut uvc = None;
                let mut ivl1 = None;
                let mut c2 = None;
                let mut ivl2 = None;
                let mut tol = None;
                let mut sols = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Cull", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        "uvc" => ::serde::de::set(&mut uvc, "uvc", __value)?,
                        "ivl1" => ::serde::de::set(&mut ivl1, "ivl1", __value)?,
                        "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                        "ivl2" => ::serde::de::set(&mut ivl2, "ivl2", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "sols" => ::serde::de::set(&mut sols, "sols", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Cull {
                    t: ::serde::de::required(t, "t")?,
                    s: ::serde::de::required(s, "s")?,
                    uvc: ::serde::de::required(uvc, "uvc")?,
                    ivl1: ::serde::de::required(ivl1, "ivl1")?,
                    c2: ::serde::de::required(c2, "c2")?,
                    ivl2: ::serde::de::required(ivl2, "ivl2")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    sols: ::serde::de::required(sols, "sols")?,
                })
            }
            "tol_pair" => {
                const __FIELDS: &[&str] = &["t", "c", "s", "p1", "tol1", "p2", "tol2"];
                let mut t = None;
                let mut c = None;
                let mut s = None;
                let mut p1 = None;
                let mut tol1 = None;
                let mut p2 = None;
                let mut tol2 = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TolPair", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                        "tol1" => ::serde::de::set(&mut tol1, "tol1", __value)?,
                        "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                        "tol2" => ::serde::de::set(&mut tol2, "tol2", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TolPair {
                    t: ::serde::de::required(t, "t")?,
                    c: ::serde::de::required(c, "c")?,
                    s: ::serde::de::required(s, "s")?,
                    p1: ::serde::de::required(p1, "p1")?,
                    tol1: ::serde::de::required(tol1, "tol1")?,
                    p2: ::serde::de::required(p2, "p2")?,
                    tol2: ::serde::de::required(tol2, "tol2")?,
                })
            }
            "gaps" => {
                const __FIELDS: &[&str] = &["t", "cp", "ep", "sol", "pairs", "count"];
                let mut t = None;
                let mut cp = None;
                let mut ep = None;
                let mut sol = None;
                let mut pairs = None;
                let mut count = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Gaps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "cp" => ::serde::de::set(&mut cp, "cp", __value)?,
                        "ep" => ::serde::de::set(&mut ep, "ep", __value)?,
                        "sol" => ::serde::de::set(&mut sol, "sol", __value)?,
                        "pairs" => ::serde::de::set(&mut pairs, "pairs", __value)?,
                        "count" => ::serde::de::set(&mut count, "count", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Gaps {
                    t: ::serde::de::required(t, "t")?,
                    cp: ::serde::de::required(cp, "cp")?,
                    ep: ::serde::de::required(ep, "ep")?,
                    sol: ::serde::de::required(sol, "sol")?,
                    pairs: ::serde::de::required(pairs, "pairs")?,
                    count: ::serde::de::required(count, "count")?,
                })
            }
            "touch_connected" => {
                const __FIELDS: &[&str] = &["t", "c", "touches"];
                let mut t = None;
                let mut c = None;
                let mut touches = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TouchConnected", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "touches" => ::serde::de::set(&mut touches, "touches", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TouchConnected {
                    t: ::serde::de::required(t, "t")?,
                    c: ::serde::de::required(c, "c")?,
                    touches: ::serde::de::required(touches, "touches")?,
                })
            }
            "touch_winding" => {
                const __FIELDS: &[&str] = &["t", "touches"];
                let mut t = None;
                let mut touches = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TouchWinding", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "touches" => ::serde::de::set(&mut touches, "touches", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TouchWinding {
                    t: ::serde::de::required(t, "t")?,
                    touches: ::serde::de::required(touches, "touches")?,
                })
            }
            "edge_through" => {
                const __FIELDS: &[&str] = &["t", "e", "p", "srf", "uv", "prm"];
                let mut t = None;
                let mut e = None;
                let mut p = None;
                let mut srf = None;
                let mut uv = None;
                let mut prm = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EdgeThrough", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "prm" => ::serde::de::set(&mut prm, "prm", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EdgeThrough {
                    t: ::serde::de::required(t, "t")?,
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    srf: ::serde::de::required(srf, "srf")?,
                    uv: ::serde::de::required(uv, "uv")?,
                    prm: ::serde::de::required(prm, "prm")?,
                })
            }
            "cci_geometry" => {
                const __FIELDS: &[&str] = &["t", "e"];
                let mut t = None;
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::CciGeometry", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::CciGeometry {
                    t: ::serde::de::required(t, "t")?,
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "face_point_class" => {
                const __FIELDS: &[&str] = &["t", "f", "p", "tol"];
                let mut t = None;
                let mut f = None;
                let mut p = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::FacePointClass", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::FacePointClass {
                    t: ::serde::de::required(t, "t")?,
                    f: ::serde::de::required(f, "f")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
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

pub(crate) fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

pub(crate) fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "serde's skip_serializing_if passes the field by reference"
)]
fn is_false(x: &bool) -> bool {
    !*x
}

pub(crate) fn build_curve(c: &CurveIn) -> Result<Curve, HarnessError> {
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

pub(crate) fn build_surface(s: &SurfIn) -> Result<Surface, HarnessError> {
    let net = s
        .net
        .iter()
        .map(|row| row.iter().map(|c| CPoint::new(c[0], c[1], c[2], c[3])).collect())
        .collect();
    let sur = NurbSurface::new(net, s.p, s.q, s.u.clone(), s.v.clone())
        .map_err(|e| harness(format!("surface: {e}")))?;
    let mut bs = BSplineSurface::from_nurb(sur, s.raw_knots);
    *bs.out_of_bounds_enabled_mut() = s.oob;
    Ok(Surface::from(bs))
}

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
        OpIn::SubInterval { t, .. } => (op::SUB_INTERVAL, t),
        OpIn::ClassifyCrvLoc { t, .. } => (op::CLASSIFY_CRV_LOC, t),
        OpIn::SetPcParams { t, .. } => (op::SET_PC_PARAMS, t),
        OpIn::SqueezeEnd { t, .. } => (op::SQUEEZE_END, t),
        OpIn::IsReferenced { t, .. } => (op::IS_REFERENCED, t),
        OpIn::MakeConsistent { t } => (op::MAKE_CONSISTENT, t),
        OpIn::Type { t, .. } => (op::TYPE, t),
        OpIn::SrcTol { t } => (op::SRC_TOL, t),
        OpIn::IvlTols { t, .. } => (op::IVL_TOLS, t),
        OpIn::ObjDim { t, .. } => (op::OBJ_DIM, t),
        OpIn::XsectCurve { t, .. } => (op::XSECT_CURVE, t),
        OpIn::Apply { t, .. } => (op::APPLY, t),
        OpIn::Angle { t, .. } => (op::ANGLE, t),
        OpIn::Cull { t, .. } => (op::CULL, t),
        OpIn::TolPair { t, .. } => (op::TOL_PAIR, t),
        OpIn::Gaps { t, .. } => (op::GAPS, t),
        OpIn::TouchConnected { t, .. } => (op::TOUCH_CONNECTED, t),
        OpIn::TouchWinding { t, .. } => (op::TOUCH_WINDING, t),
        OpIn::EdgeThrough { t, .. } => (op::EDGE_THROUGH, t),
        OpIn::CciGeometry { t, .. } => (op::CCI_GEOMETRY, t),
        OpIn::FacePointClass { t, .. } => (op::FACE_POINT_CLASS, t),
    }
}

// ---- Rust side --------------------------------------------------------------------------

/// A pool handle: index and kind.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct H(pub(crate) usize, pub(crate) ClassObjectKind);

impl ClassObject for H {
    fn class_kind(&self) -> ClassObjectKind {
        self.1
    }
}

/// A solution handle naming nothing.
#[derive(Debug, Clone, Copy, PartialEq)]
struct NoObj;

impl SolutionObject for NoObj {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

pub(crate) enum PoolObj {
    Curve(Curve),
    Surface(Surface),
    Point(Vec3),
    Bare,
}

pub(crate) struct Pool {
    pub(crate) objs: Vec<PoolObj>,
    pub(crate) handles: Vec<H>,
    pub(crate) kinds: Vec<usize>,
    /// A real B-rep whose entities are the pool handles from `first` on (unit
    /// `intersect.curve_class_p7`); the other topology handles are bare stand-ins.
    pub(crate) topo: Option<PoolTopology>,
    /// Without `topo`: the vertex, edge and face stand-ins as B-rep records
    /// ([`BareTopology`]).
    pub(crate) bare: BareTopology,
}

/// The B-rep behind pool handles `first..first + entities.len()`.
pub(crate) struct PoolTopology {
    pub(crate) brep: Brep,
    pub(crate) first: usize,
    pub(crate) entities: Vec<EntityRef>,
}

impl Pool {
    /// The B-rep entity of handle `o`, if it is one.
    fn entity(&self, o: H) -> Option<(&Brep, EntityRef)> {
        let t = self.topo.as_ref()?;
        let e = *t.entities.get(o.0.checked_sub(t.first)?)?;
        Some((&t.brep, e))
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

/// The shim's topology objects as records of one B-rep, so that topology handles resolve
/// through the [`ClassGeometry`] hooks to the ported topology members. The shims build
/// default-constructed `SmVertex` / `SmEdge` / `SmFace` objects with only `m_pCurve` /
/// `m_pSurface` set, never joined to a B-rep; their records here are in that state: a vertex
/// at the origin with tolerance `0` and no vertex uses ([`Vertex::default`]), an edge with
/// the curve, the empty interval, tolerance `0` and no edge uses, a face with the surface
/// and nothing else ([`Face::new`]; its shell is a placeholder no list names).
#[derive(Default)]
pub(crate) struct BareTopology {
    pub(crate) brep: Brep,
    /// Per pool object: its entity (vertex, edge and face objects).
    pub(crate) ents: Vec<Option<EntityRef>>,
    /// Per pool object: for an edge object, the pool index of the curve it shares with the
    /// shim's `SmEdge::m_pCurve`.
    pub(crate) edge_curve: Vec<Option<usize>>,
}

impl BareTopology {
    /// Appends the record of a pool object of kind `kind`: an edge on `curve` (its pool
    /// index and curve), a face on `surface`, nothing for other kinds.
    pub(crate) fn push(
        &mut self,
        kind: ClassObjectKind,
        curve: Option<(usize, &Curve)>,
        surface: Option<&Surface>,
    ) -> Result<(), HarnessError> {
        let e = |e: SolidError| harness(e.to_string());
        let ent = match kind {
            ClassObjectKind::Vertex => Some(EntityRef::Vertex(
                self.brep.add_vertex_record(Vertex::default()).map_err(e)?,
            )),
            ClassObjectKind::Edge => Some(EntityRef::Edge(
                self.brep
                    .add_edge_record(Edge {
                        // never read: an edge's vertices are those of its (absent) edge uses
                        vertices: [VertexId::from_index(u32::MAX); 2],
                        edgeuses: Vec::new(),
                        interval: Extent1d::new(),
                        tolerance: 0.0,
                        curve: curve.map(|(_, c)| c.clone()),
                    })
                    .map_err(e)?,
            )),
            ClassObjectKind::Face => {
                let shell = self.brep.add_shell().map_err(e)?;
                let mut face = Face::new(shell);
                face.surface = surface.cloned();
                Some(EntityRef::Face(self.brep.add_face_record(face).map_err(e)?))
            }
            _ => None,
        };
        self.ents.push(ent);
        self.edge_curve
            .push(curve.filter(|_| kind == ClassObjectKind::Edge).map(|(i, _)| i));
        Ok(())
    }

    /// The entity of pool object `i`.
    pub(crate) fn ent(&self, i: usize) -> Option<EntityRef> {
        self.ents.get(i).copied().flatten()
    }

    /// [`ClassGeometry::topology_entity`] of pool object `i`.
    pub(crate) fn entity(&self, i: usize) -> Option<(&Brep, EntityRef)> {
        self.ent(i).map(|e| (&self.brep, e))
    }

    /// The pool index of entity `e`.
    pub(crate) fn index_of(&self, e: EntityRef) -> Option<usize> {
        self.ents.iter().position(|t| *t == Some(e))
    }

    /// [`ClassGeometry::classification_vertex_point`] of pool object `i`.
    pub(crate) fn vertex_point(&self, i: usize) -> Option<Vec3> {
        match self.ent(i)? {
            EntityRef::Vertex(v) => topo_vertex::point(&self.brep, v).ok(),
            _ => None,
        }
    }

    /// [`ClassGeometry::topology_zone_tol_3d`] of pool object `i` (`GetTolerance`).
    pub(crate) fn zone_tol_3d(&self, i: usize) -> Option<f64> {
        match self.ent(i)? {
            EntityRef::Vertex(v) => topo_vertex::tolerance(&self.brep, v).ok(),
            EntityRef::Edge(e) => topo_edge::tolerance(&self.brep, e).ok(),
            EntityRef::Face(f) => topo_face::tolerance(&self.brep, f).ok(),
            _ => None,
        }
    }

    /// Pool curve `i` was edited: the edges sharing it (in the shim) follow.
    pub(crate) fn curve_edited(&mut self, i: usize, c: &Curve) {
        for j in 0..self.ents.len() {
            if self.edge_curve.get(j).copied().flatten() != Some(i) {
                continue;
            }
            if let Some(EntityRef::Edge(e)) = self.ent(j) {
                if let Ok(r) = self.brep.edge_mut(e) {
                    r.curve = Some(c.clone());
                }
            }
        }
    }

    /// The pool index of the curve `c` is (by address) when it is an edge's curve: the
    /// pool curve the shim's edge shares.
    pub(crate) fn pool_curve_of(&self, c: &Curve) -> Option<usize> {
        self.ents.iter().enumerate().find_map(|(j, t)| match t {
            Some(EntityRef::Edge(e)) => match self.brep.edge(*e) {
                Ok(r) if r.curve.as_ref().is_some_and(|x| core::ptr::eq(x, c)) => {
                    self.edge_curve.get(j).copied().flatten()
                }
                _ => None,
            },
            _ => None,
        })
    }
}

impl Pool {
    pub(crate) fn handle(&self, i: Option<usize>) -> Result<Option<H>, HarnessError> {
        i.map(|i| {
            self.handles
                .get(i)
                .copied()
                .ok_or_else(|| harness("object index out of range"))
        })
        .transpose()
    }

    pub(crate) fn curve_at(&self, i: Option<usize>) -> Result<Option<&Curve>, HarnessError> {
        match i {
            None => Ok(None),
            Some(i) => match self.objs.get(i) {
                Some(PoolObj::Curve(c)) => Ok(Some(c)),
                _ => Err(harness("not a curve")),
            },
        }
    }

    pub(crate) fn surface_at(&self, i: Option<usize>) -> Result<Option<&Surface>, HarnessError> {
        match i {
            None => Ok(None),
            Some(i) => match self.objs.get(i) {
                Some(PoolObj::Surface(s)) => Ok(Some(s)),
                _ => Err(harness("not a surface")),
            },
        }
    }

    /// Takes curve `i` out of the pool (to edit it); put it back with [`Pool::put_curve`].
    fn take_curve(&mut self, i: usize) -> Result<Curve, HarnessError> {
        match self.objs.get_mut(i) {
            Some(slot @ PoolObj::Curve(_)) => match core::mem::replace(slot, PoolObj::Bare) {
                PoolObj::Curve(c) => Ok(c),
                _ => Err(harness("not a curve")),
            },
            _ => Err(harness("not a curve")),
        }
    }

    /// Edge object `j`'s B-rep record was edited: the pool curve it shares (in the shim,
    /// `SmEdge::m_pCurve` is that pool object) follows, with the other edges on it.
    fn edge_curve_edited(&mut self, j: usize) {
        let Some(i) = self.bare.edge_curve.get(j).copied().flatten() else {
            return;
        };
        let Some(EntityRef::Edge(e)) = self.bare.ent(j) else {
            return;
        };
        let Some(c) = self.bare.brep.edge(e).ok().and_then(|r| r.curve.clone()) else {
            return;
        };
        self.put_curve(i, c);
    }

    fn put_curve(&mut self, i: usize, c: Curve) {
        // the shim's edges share the pool curve: keep their records in step
        self.bare.curve_edited(i, &c);
        if let Some(slot) = self.objs.get_mut(i) {
            *slot = PoolObj::Curve(c);
        }
    }
}

pub(crate) fn class_kind_of(k: usize) -> ClassObjectKind {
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

pub(crate) fn obj_kind(o: &ObjIn) -> usize {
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

pub(crate) fn build_pool(objects: &[ObjIn]) -> Result<Pool, HarnessError> {
    let mut pool = Pool {
        objs: Vec::new(),
        handles: Vec::new(),
        kinds: Vec::new(),
        topo: None,
        bare: BareTopology::default(),
    };
    for (i, o) in objects.iter().enumerate() {
        let k = obj_kind(o);
        let obj = match o {
            ObjIn::Curve(c) => PoolObj::Curve(build_curve(c)?),
            ObjIn::Plane { o, n } => {
                PoolObj::Surface(Surface::from(Plane::from_normal(v3(*o), v3(*n))))
            }
            ObjIn::Bsurf(s) => PoolObj::Surface(build_surface(s)?),
            ObjIn::Point(p) => PoolObj::Point(v3(*p)),
            _ => PoolObj::Bare,
        };
        // the curve of an edge object, the surface of a face object (earlier pool objects;
        // the shim rejects any other)
        let edge_curve = match o {
            ObjIn::Edge(c) => *c,
            _ => None,
        };
        let face_surface = match o {
            ObjIn::Face(sf) => *sf,
            _ => None,
        };
        let curve = match edge_curve.map(|c| (c, pool.objs.get(c))) {
            Some((c, Some(PoolObj::Curve(x)))) => Some((c, x)),
            _ => None,
        };
        let surface = match face_surface.and_then(|sf| pool.objs.get(sf)) {
            Some(PoolObj::Surface(x)) => Some(x),
            _ => None,
        };
        pool.bare.push(class_kind_of(k), curve, surface)?;
        pool.objs.push(obj);
        pool.handles.push(H(i, class_kind_of(k)));
        pool.kinds.push(k);
    }
    Ok(pool)
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
pub(crate) fn status(e: &SolidError) -> f64 {
    match e {
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        _ => -1.0,
    }
}

/// A Rust failure: deferred for `Unported`, refused with the status of an operation
/// upstream never fails on (its input is undefined upstream), a harness error otherwise.
pub(crate) enum Fail {
    Deferred(Box<Output>),
    Refused(f64),
    /// An op outside its input contract (undefined upstream).
    Undefined(&'static str),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// The output of a case refused with status `s`.
pub(crate) fn refused(s: f64) -> Output {
    Output::err(format!("refused_{s}"))
}

/// `Ok(v)` or the status; `Unported` defers the case.
pub(crate) fn st<T>(r: solidcore::Result<T>) -> Result<Result<T, f64>, Fail> {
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
pub(crate) fn must<T>(r: solidcore::Result<T>) -> Result<T, Fail> {
    st(r)?.map_err(Fail::Refused)
}

pub(crate) fn id(h: Option<H>) -> f64 {
    h.map_or(-1.0, |h| h.0 as f64)
}

pub(crate) fn put_pc(o: &mut Vec<f64>, pc: &PointClassification<H>) {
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

/// The curve record.
pub(crate) fn put_curve(k: &Kernel, o: &mut Vec<f64>, c: &Curve) {
    let ivl = c.natural_interval();
    o.extend([ivl.min(), ivl.max()]);
    let base = match c.kind() {
        CurveKind::BSpline(x) => Some(x),
        CurveKind::Ellipse(x) => Some(x.base()),
        CurveKind::Hyperbola(x) => Some(x.base()),
        CurveKind::Parabola(x) => Some(x.base()),
        CurveKind::Line(x) => Some(x.base()),
        _ => None,
    };
    match base.and_then(|x| x.gw_nurb()) {
        Some(cur) => o.extend([cur.n() as f64, cur.m() as f64]),
        None => o.extend([-1.0, -1.0]),
    }
    for i in 0..=6 {
        match c.evaluate_point(k, ivl.evaluate(f64::from(i) / 6.0)) {
            Ok(p) => o.extend([0.0, p.x, p.y, p.z]),
            Err(e) => o.push(status(&e)),
        }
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

fn touch_list(pool: &Pool, ts: &[TouchIn]) -> Result<Vec<TouchData<H>>, HarnessError> {
    ts.iter()
        .map(|t| {
            Ok(TouchData {
                connected_to: pool.handle(t.c)?,
                loop_dir: CrvDirOnFaceType::from_code(t.dir).ok_or_else(|| harness("bad dir"))?,
                loop_index: t.li,
                param: t.prm,
                pt_classify_index: t.pi,
                pt_classify: pool.handle(t.pc)?,
            })
        })
        .collect()
}

fn put_touch(o: &mut Vec<f64>, t: &TouchData<H>) {
    o.extend([
        id(t.connected_to),
        f64::from(t.loop_dir.code()),
        t.loop_index as f64,
        t.param,
        t.pt_classify_index as f64,
        id(t.pt_classify),
    ]);
}

fn uvp(q: [f64; 2]) -> Point2 {
    Point2::new(q[0], q[1])
}

#[allow(clippy::too_many_lines)]
fn rust_run(s: &Script) -> Result<Vec<f64>, Fail> {
    let k = crate::runner_kernel();
    let mut pool = build_pool(&s.objects)?;
    if let Some(face) = &s.face {
        add_face(&k, &mut pool, face)?;
    }
    let mut ccs: [CurveClassification<H>; 2] =
        [CurveClassification::new(&k), CurveClassification::new(&k)];
    let mut o: Vec<f64> = Vec::new();
    let mut deferred: Option<Box<Output>> = None;
    for x in &s.ops {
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
                        pc_mut(must(cc.at_mut(*j))?, *w)?.set_uv_param(Point2::new(*u, *v));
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
                    OpIn::SubInterval { j, .. } => {
                        let e = must(cc.sub_interval(*j))?;
                        o.extend([0.0, e.min(), e.max()]);
                    }
                    OpIn::ClassifyCrvLoc { j, w, prm, .. } => {
                        let pc = match *w {
                            0 => must(cc.at(*j))?.start,
                            1 => must(cc.at(*j))?.mid,
                            _ => must(cc.at(*j))?.end,
                        };
                        let p = must(cc.classify_crv_loc(&k, &pool, &pc, *prm))?;
                        o.extend([0.0, p.x, p.y, p.z]);
                    }
                    OpIn::SetPcParams { mids, .. } => {
                        let r = cc.set_point_class_parameters(&k, &pool, *mids);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::SqueezeEnd { j, .. } => {
                        let pos = must(cc.find_best_squeeze_end(*j))?;
                        o.extend([0.0, f64::from(pos.code())]);
                    }
                    OpIn::IsReferenced { obj, .. } => {
                        o.extend([0.0, b(cc.is_referenced(pool.handle(*obj)?))]);
                    }
                    OpIn::MakeConsistent { .. } => {
                        let r = cc_mod::make_consistent_classifications(&k, &pool, cc);
                        o.push(st(r)?.err().unwrap_or(0.0));
                    }
                    OpIn::Type { types, .. } => {
                        o.extend([0.0, cc.type_code() as f64]);
                        o.extend(types.iter().map(|&ty| b(cc.is_kind_of(ty))));
                        o.push(CURVE_CLASSIFICATION_TYPE_STRING.len() as f64);
                        o.extend(CURVE_CLASSIFICATION_TYPE_STRING.bytes().map(f64::from));
                    }
                    OpIn::SrcTol { .. } => {
                        o.extend([
                            0.0,
                            cc_mod::src_zone_tol_3d_of(&k, Some(&*cc)),
                            cc_mod::src_zone_tol_3d_of::<H>(&k, None),
                        ]);
                    }
                    OpIn::IvlTols { j, .. } => {
                        let ivl = *must(cc.at(*j))?;
                        let obj_tol = must(cc_mod::interval_obj_zone_tol_3d(&k, &pool, Some(&ivl)))?;
                        let none = must(cc_mod::interval_obj_zone_tol_3d::<H>(&k, &pool, None))?;
                        o.extend([
                            0.0,
                            cc_mod::src_zone_tol_3d_of(&k, Some(&*cc)),
                            obj_tol,
                            none,
                            ivl.scaled_zero(),
                        ]);
                    }
                    OpIn::ObjDim { obj, .. } => {
                        o.extend([0.0, f64::from(cc_mod::object_dimension(pool.handle(*obj)?))]);
                    }
                    _ => {}
                }
            }
            // the free functions (they may edit pool curves)
            let cc = ccs.get(t).cloned().ok_or_else(|| harness("bad target"))?;
            match x {
                OpIn::XsectCurve {
                    c, tol, uvc, srf, uv, prm, dev, p, ..
                } => {
                    let ci = c.ok_or_else(|| harness("no curve"))?;
                    let mut curve = pool.take_curve(ci)?;
                    let mut uv_curves = Vec::new();
                    for u in uvc {
                        let ui = u.ok_or_else(|| harness("no uv curve"))?;
                        match pool.curve_at(Some(ui))?.map(Curve::kind) {
                            Some(CurveKind::BSpline(bs)) => uv_curves.push(bs.clone()),
                            _ => return Err(harness("uv curve not a B-spline").into()),
                        }
                    }
                    let surfaces: Vec<&Surface> = srf
                        .iter()
                        .map(|x| pool.surface_at(*x)?.ok_or_else(|| harness("no surface")))
                        .collect::<Result<_, _>>()?;
                    let uvs: Vec<Point2> = uv.iter().map(|q| uvp(*q)).collect();
                    let r = cc_mod::set_xsect_curve_through_point(
                        &k,
                        &mut curve,
                        zone_tol3d(&k, *tol),
                        &mut uv_curves,
                        &surfaces,
                        &uvs,
                        *prm,
                        v3(*p),
                    );
                    let r = match st(r) {
                        Ok(r) => r,
                        Err(f) => {
                            pool.put_curve(ci, curve);
                            return Err(f);
                        }
                    };
                    match r {
                        Ok(r) => {
                            o.extend([
                                if r.success { 0.0 } else { 1001.0 },
                                b(r.modified_curve),
                                r.param,
                                r.deviation.unwrap_or(*dev),
                                b(r.set_3d_point),
                                r.point_3d.x,
                                r.point_3d.y,
                                r.point_3d.z,
                            ]);
                            put_curve(&k, &mut o, &curve);
                            for (u, bs) in uvc.iter().zip(uv_curves) {
                                let ui = u.ok_or_else(|| harness("no uv curve"))?;
                                let c = Curve::from(bs);
                                put_curve(&k, &mut o, &c);
                                pool.put_curve(ui, c);
                            }
                            pool.put_curve(ci, curve);
                        }
                        Err(s) => {
                            pool.put_curve(ci, curve);
                            return Err(Fail::Refused(s));
                        }
                    }
                }
                OpIn::Apply {
                    use_cc,
                    edge,
                    emate,
                    srf,
                    uv,
                    sol,
                    sss,
                    ..
                } => {
                    let src = if *use_cc { cc.curve() } else { None };
                    let src_tol = cc_mod::src_zone_tol_3d_of(&k, use_cc.then_some(&cc));
                    let mut curve = match src {
                        Some(h) => Some((h.0, pool.take_curve(h.0)?)),
                        None => None,
                    };
                    let mut solution: Solution<NoObj> = Solution::new();
                    solution.solution_type = SolutionType::SingleValue;
                    solution.start.parameters[0] = sol[0];
                    solution.start.parameters[1] = sol[1];
                    solution.start.solution_value = sol[2];
                    let r = {
                        let sp = |i: usize| -> Result<Option<(&Surface, Point2)>, HarnessError> {
                            let s = srf.get(i).copied().flatten();
                            let q = uv.get(i).copied().unwrap_or([0.0, 0.0]);
                            Ok(pool.surface_at(s)?.map(|s| (s, uvp(q))))
                        };
                        let input = ApplyPointSolutionInput {
                            src_zone_tol_3d: src_tol,
                            edge: pool.handle(*edge)?,
                            emate: pool.handle(*emate)?,
                            class_curve_surface1: sp(0)?,
                            class_curve_surface2: sp(1)?,
                            edge_curve_surface1: sp(2)?,
                            edge_curve_surface2: sp(3)?,
                        };
                        cc_mod::apply_point_solution(
                            &k,
                            curve.as_mut().map(|(_, c)| c),
                            &input,
                            &mut solution,
                            v3(*sss),
                        )
                    };
                    let res = st(r);
                    let done = |pool: &mut Pool, curve: Option<(usize, Curve)>| {
                        if let Some((i, c)) = curve {
                            pool.put_curve(i, c);
                        }
                    };
                    let r = match res {
                        Ok(Ok(r)) => r,
                        Ok(Err(s)) => {
                            done(&mut pool, curve);
                            return Err(Fail::Refused(s));
                        }
                        Err(f) => {
                            done(&mut pool, curve);
                            return Err(f);
                        }
                    };
                    o.extend([
                        if r.success { 0.0 } else { 1001.0 },
                        r.sss_point.x,
                        r.sss_point.y,
                        r.sss_point.z,
                        b(r.sss_point_flag),
                        b(r.modified_curve),
                        b(r.modified_edge_curve),
                        b(r.modified_mate_curve),
                        r.deviation,
                        solution.start.parameters[0],
                        solution.start.parameters[1],
                    ]);
                    if let Some((_, c)) = &curve {
                        put_curve(&k, &mut o, c);
                    }
                    done(&mut pool, curve);
                }
                OpIn::Angle { c1, t1, c2, t2, dev, .. } => {
                    let a = must(cc_mod::get_curve_curve_angle(
                        &k, pool.curve_at(*c1)?,
                        *t1,
                        pool.curve_at(*c2)?,
                        *t2,
                        *dev,
                    ))?;
                    o.extend([0.0, a]);
                }
                OpIn::Cull {
                    s, uvc, ivl1, c2, ivl2, tol, sols, ..
                } => {
                    let mut arr: SolutionArray<NoObj> = SolutionArray::new();
                    for x in sols {
                        let mut sol: Solution<NoObj> = Solution::new();
                        sol.solution_type = *SolutionType::ALL
                            .get(x.ty)
                            .ok_or_else(|| harness("bad solution type"))?;
                        sol.start.parameters[0] = x.s[0];
                        sol.start.parameters[1] = x.s[1];
                        sol.end.parameters[0] = x.e[0];
                        sol.end.parameters[1] = x.e[1];
                        sol.start.solution_value = x.value;
                        arr.add(&sol);
                    }
                    let r = cc_mod::cull_or_refine_cci_in_3d(
                        &k,
                        pool.surface_at(*s)?.ok_or_else(|| harness("no surface"))?,
                        pool.curve_at(*uvc)?.ok_or_else(|| harness("no uv curve"))?,
                        &Extent1d::from_min_max(ivl1[0], ivl1[1]),
                        pool.curve_at(*c2)?.ok_or_else(|| harness("no curve"))?,
                        &Extent1d::from_min_max(ivl2[0], ivl2[1]),
                        *tol,
                        &mut arr,
                    );
                    o.push(st(r)?.err().unwrap_or(0.0));
                    o.push(arr.len() as f64);
                    for x in arr.as_slice() {
                        o.extend([
                            f64::from(x.solution_type.code()),
                            x.start.parameters[0],
                            x.start.parameters[1],
                            x.end.parameters[0],
                            x.end.parameters[1],
                            x.start.solution_value,
                        ]);
                    }
                }
                OpIn::TolPair {
                    c, s, p1, tol1, p2, tol2, ..
                } => {
                    let v = must(cc_mod::xsect_tol_2d_or_3d_for_classify_pair(
                        &k,
                        pool.curve_at(*c)?.ok_or_else(|| harness("no curve"))?,
                        pool.surface_at(*s)?,
                        *p1,
                        zone_tol3d(&k, *tol1),
                        *p2,
                        zone_tol3d(&k, *tol2),
                    ))?;
                    o.extend([0.0, v]);
                }
                OpIn::Gaps {
                    cp, ep, sol, pairs, count, ..
                } => {
                    let mut solution: Solution<NoObj> = Solution::new();
                    solution.start.parameters[0] = sol[0];
                    solution.start.parameters[1] = sol[1];
                    let mut surfaces = Vec::new();
                    let mut uvcs = Vec::new();
                    for (s, u) in pairs {
                        surfaces.push(pool.surface_at(*s)?.ok_or_else(|| harness("no surface"))?);
                        uvcs.push(pool.curve_at(*u)?);
                    }
                    let r = must(cc_mod::get_cci_surface_gaps(
                        &k,
                        v3(*cp),
                        v3(*ep),
                        &solution,
                        &surfaces,
                        &uvcs,
                        *count,
                    ))?;
                    o.extend([
                        if r.success { 0.0 } else { 1001.0 },
                        r.curve_edge_gap,
                        r.curve_surface_gap,
                        r.edge_surface_gap,
                        r.uv_points.len() as f64,
                    ]);
                    for q in &r.uv_points {
                        o.extend([q.x, q.y]);
                    }
                }
                OpIn::TouchConnected { c, touches, .. } => {
                    let list = touch_list(&pool, touches)?;
                    let out = cc_mod::get_connected_touches(pool.handle(*c)?, &list);
                    o.extend([0.0, out.len() as f64, out.len() as f64]);
                    for t in &out {
                        put_touch(&mut o, t);
                    }
                }
                OpIn::TouchWinding { touches, .. } => {
                    let list = touch_list(&pool, touches)?;
                    let (w, ot) = must(cc_mod::get_winding_count(&list))?;
                    let code = match ot {
                        solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Unknown => 0.0,
                        solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Same => 1.0,
                        solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite => 2.0,
                    };
                    o.extend([0.0, w as f64, code]);
                }
                OpIn::EdgeThrough { e, p, srf, uv, prm, .. } => {
                    let h = pool.handle(*e)?.ok_or_else(|| harness("no edge"))?;
                    let Some((_, EntityRef::Edge(eid))) = pool.topology_entity(h) else {
                        return Err(harness("edge handle without an edge").into());
                    };
                    // the shim's surfaces are pool objects the edge edit never touches
                    let owned: Vec<Surface> = srf
                        .iter()
                        .map(|x| pool.surface_at(*x)?.cloned().ok_or_else(|| harness("no surface")))
                        .collect::<Result<_, _>>()?;
                    let surfaces: Vec<&Surface> = owned.iter().collect();
                    let uvs: Vec<Point2> = uv.iter().map(|q| uvp(*q)).collect();
                    let brep = match pool.topo.as_mut() {
                        Some(t) => &mut t.brep,
                        None => &mut pool.bare.brep,
                    };
                    let r = cc_mod::p1::set_xsect_edge_through_point_in(
                        &k,
                        brep,
                        eid,
                        v3(*p),
                        &surfaces,
                        &uvs,
                        *prm,
                    );
                    // the shim's edge shares its pool curve: an edited edge curve is that curve
                    if pool.topo.is_none() {
                        pool.edge_curve_edited(e.unwrap_or(usize::MAX));
                    }
                    match st(r)? {
                        Ok(r) => o.extend([
                            if r.success { 0.0 } else { 1001.0 },
                            r.param,
                            r.deviation.unwrap_or(-7.0),
                            b(r.modified_curve),
                        ]),
                        Err(s) => o.extend([s, *prm, -7.0, 0.0]),
                    }
                }
                OpIn::CciGeometry { e, .. } => {
                    let h = pool.handle(*e)?.ok_or_else(|| harness("no edge"))?;
                    match st(cc_mod::p1::get_cci_geometry_in(&pool, &cc, h))? {
                        Ok(r) => o.extend([
                            0.0,
                            r.surfaces.len() as f64,
                            r.edge_surface_count as f64,
                        ]),
                        Err(s) => o.extend([s, 0.0, 0.0]),
                    }
                }
                OpIn::FacePointClass { f, p, tol, .. } => {
                    let h = pool.handle(*f)?.ok_or_else(|| harness("no face"))?;
                    let Some((_, EntityRef::Face(fid))) = pool.topology_entity(h) else {
                        return Err(harness("face handle without a face").into());
                    };
                    let mut pc = PointClassification::<EntityRef>::new(zone_tol3d(&k, USE_DEFAULT));
                    let brep = match pool.topo.as_mut() {
                        Some(t) => &mut t.brep,
                        None => &mut pool.bare.brep,
                    };
                    let r = cc_mod::p1::compute_face_point_class_in(
                        &k,
                        brep,
                        fid,
                        v3(*p),
                        zone_tol3d(&k, *tol),
                        &mut pc,
                    );
                    // the status, then the whole classification (also on failure, as the shim)
                    o.push(match st(r)? {
                        Ok(()) => 0.0,
                        Err(s) => s,
                    });
                    let pc = pc
                        .map_objects(&mut |e| {
                            pool.topology_handle(e).ok_or_else(|| {
                                SolidError::invalid_input("difftest", "entity without a pool handle")
                            })
                        })
                        .map_err(|e| harness(e.to_string()))?;
                    put_pc(&mut o, &pc);
                }
                _ => {}
            }
            put_cc(&mut o, &k, &cc);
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

// ---- generation -------------------------------------------------------------------------

pub(crate) fn rp(rng: &mut Rng, s: f64) -> [f64; 3] {
    rng.point3(-s, s)
}

/// A random clamped B-spline (sometimes rational or 2D).
pub(crate) fn gen_bspline(rng: &mut Rng) -> BSplineIn {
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

/// A piecewise-C0 cubic (an intersector approximation) near the line `o + s d`, `s` in
/// `[0, len]`, offset by up to `off`, over `[a, a + plen]`.
fn gen_xsect_cubic(rng: &mut Rng, o: [f64; 3], d: [f64; 3], len: f64, off: f64) -> BSplineIn {
    let segs = 1 + rng.below(3) as usize;
    let n = 3 * segs;
    let a = if rng.chance(0.5) { 0.0 } else { rng.uniform(-3.0, 3.0) };
    let plen = if rng.chance(0.5) { 1.0 } else { rng.uniform(0.5, 20.0) };
    let mut u = vec![a; 4];
    for s in 1..segs {
        let k = a + plen * s as f64 / segs as f64;
        u.extend([k, k, k]);
    }
    u.extend([a + plen; 4]);
    let cpts = (0..=n)
        .map(|i| {
            let s = len * i as f64 / n as f64;
            let e = rp(rng, off);
            [o[0] + s * d[0] + e[0], o[1] + s * d[1] + e[1], o[2] + s * d[2] + e[2], NOW]
        })
        .collect();
    BSplineIn {
        dim: 3,
        oob: false,
        cpts,
        p: 3,
        u,
    }
}

pub(crate) fn gen_curve(rng: &mut Rng) -> CurveIn {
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
pub(crate) fn gen_surface(rng: &mut Rng, o: [f64; 3], x: [f64; 3], y: [f64; 3], sz: f64, bump: f64) -> SurfIn {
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
        raw_knots: false,
        net,
        p,
        q,
        u,
        v,
    }
}

/// Pool indices of objects of kind `k`.
pub(crate) fn of_kind(objs: &[ObjIn], k: usize) -> Vec<usize> {
    objs.iter()
        .enumerate()
        .filter(|(_, o)| obj_kind(o) == k)
        .map(|(i, _)| i)
        .collect()
}

pub(crate) fn pick(rng: &mut Rng, v: &[usize]) -> Option<usize> {
    rng.choose(v).copied()
}

pub(crate) fn maybe(rng: &mut Rng, v: &[usize], p_none: f64) -> Option<usize> {
    if rng.chance(p_none) {
        None
    } else {
        pick(rng, v)
    }
}

/// A unit-ish random direction.
pub(crate) fn dir(rng: &mut Rng) -> [f64; 3] {
    let mut d = rp(rng, 1.0);
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if l < 0.1 {
        d = [1.0, 0.0, 0.0];
    } else {
        d = [d[0] / l, d[1] / l, d[2] / l];
    }
    d
}

pub(crate) fn cross(a: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    [
        a[1] * c[2] - a[2] * c[1],
        a[2] * c[0] - a[0] * c[2],
        a[0] * c[1] - a[1] * c[0],
    ]
}

pub(crate) fn norm(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    if l < 1e-9 {
        [0.0, 0.0, 1.0]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

/// The base pool: curves, planes and B-spline surfaces, points, topology and stand-ins.
pub(crate) fn gen_objects(rng: &mut Rng) -> Vec<ObjIn> {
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

/// A 2D B-spline (degree 1 or 2) roughly along a chord of the UV domain of `srf` (the
/// unit square for anything but a B-spline surface), sometimes reaching past it.
fn gen_uv_line(rng: &mut Rng, srf: Option<&ObjIn>) -> BSplineIn {
    let (u0, u1, v0, v1) = match srf {
        Some(ObjIn::Bsurf(sf)) => (
            sf.u.first().copied().unwrap_or(0.0),
            sf.u.last().copied().unwrap_or(1.0),
            sf.v.first().copied().unwrap_or(0.0),
            sf.v.last().copied().unwrap_or(1.0),
        ),
        _ => (0.0, 1.0, 0.0, 1.0),
    };
    let reach = if rng.chance(0.2) { 0.3 } else { 0.0 };
    let corner = |rng: &mut Rng| {
        [
            rng.uniform(u0 - reach * (u1 - u0), u1 + reach * (u1 - u0)),
            rng.uniform(v0 - reach * (v1 - v0), v1 + reach * (v1 - v0)),
        ]
    };
    let pa = corner(rng);
    let pb = corner(rng);
    let deg = 1 + rng.below(2) as usize;
    let cnt = deg + 1 + rng.below(2) as usize;
    let cpts = (0..cnt)
        .map(|i| {
            let f = i as f64 / (cnt - 1) as f64;
            [
                pa[0] + f * (pb[0] - pa[0]) + rng.uniform(-0.05, 0.05) * (u1 - u0),
                pa[1] + f * (pb[1] - pa[1]) + rng.uniform(-0.05, 0.05) * (v1 - v0),
                NOZ,
                NOW,
            ]
        })
        .collect();
    let mut u = vec![0.0; deg + 1];
    u.extend((1..cnt - deg).map(|i| i as f64 / (cnt - deg) as f64));
    u.extend(vec![1.0; deg + 1]);
    BSplineIn { dim: 2, oob: false, cpts, p: deg, u }
}

pub(crate) fn gen_tol(rng: &mut Rng) -> f64 {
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

/// A class / object pair for `SetClassObject`.
fn gen_class(rng: &mut Rng, objs: &[ObjIn], topo: bool) -> (i32, Option<usize>) {
    let choices: &[(i32, usize)] = if topo {
        &[(102, kind::FACE), (103, kind::EDGE), (104, kind::VERTEX), (106, kind::CURVE), (107, kind::PLANE)]
    } else {
        &[(106, kind::CURVE), (106, kind::CURVE), (107, kind::PLANE), (107, kind::BSURF), (105, kind::POINT)]
    };
    if rng.chance(0.1) {
        return (*rng.choose(&[100, 110]).unwrap_or(&100), None);
    }
    let &(c, k) = rng.choose(choices).unwrap_or(&(106, kind::CURVE));
    (c, pick(rng, &of_kind(objs, k)))
}

/// Ops on the classification containers.
fn gen_container_op(rng: &mut Rng, objs: &[ObjIn], t: usize, size: usize, topo: bool) -> OpIn {
    let j = rng.below(size.max(1) as u64) as usize;
    let w = rng.below(3) as usize;
    let curves = of_kind(objs, kind::CURVE);
    let surfs: Vec<usize> = of_kind(objs, kind::PLANE)
        .into_iter()
        .chain(of_kind(objs, kind::BSURF))
        .collect();
    let all: Vec<usize> = (0..objs.len()).collect();
    match rng.below(40) {
        0..=1 => OpIn::SetSize { t, n: rng.below(7) as usize },
        2 => OpIn::RemoveAt { t, j: rng.below(size as u64 + 2) as usize },
        3..=5 => {
            let a = rng.uniform(-5.0, 5.0);
            OpIn::IvlSet { t, j, a, b: a + rng.uniform(-1.0, 5.0) }
        }
        6 => OpIn::IvlSetMin { t, j, v: rng.uniform(-5.0, 5.0) },
        7 => OpIn::IvlSetMax { t, j, v: rng.uniform(-5.0, 5.0) },
        8 => OpIn::IvlReset { t, j },
        9 => OpIn::IvlAssign { t, j, k: rng.below(3) as usize },
        10 => {
            let a = rng.uniform(-5.0, 5.0);
            OpIn::IvlNew {
                t,
                j,
                with: rng.chance(0.5),
                owner: rng.chance(0.5),
                a,
                b: a + rng.uniform(0.0, 3.0),
            }
        }
        11..=14 => {
            let (class, obj) = gen_class(rng, objs, topo);
            OpIn::PcSetClass { t, j, w, class, obj }
        }
        15 => OpIn::PcSetT { t, j, w, v: rng.uniform(-5.0, 5.0) },
        16 => OpIn::PcSetUv { t, j, w, u: rng.uniform(-5.0, 5.0), v: rng.uniform(-5.0, 5.0) },
        17 => OpIn::PcSetGap { t, j, w, g: *rng.choose(&[0.0, 1e-6, 1e-3, 0.5]).unwrap_or(&0.0) },
        18 => OpIn::PcSetSss { t, j, w, p: rp(rng, 10.0) },
        19 => OpIn::PcSetPresnap { t, j, w, v: if rng.chance(0.3) { BIG } else { rng.uniform(-5.0, 5.0) } },
        20 => OpIn::PcSetSrcTol { t, j, w, tol: gen_tol(rng) },
        21..=22 => OpIn::SetCurve { t, obj: maybe(rng, &curves, 0.1), owned: rng.chance(0.3) },
        23 => OpIn::SetSurface1 { t, obj: maybe(rng, &surfs, 0.2) },
        24 => OpIn::SetSurface2 { t, obj: maybe(rng, &surfs, 0.2) },
        25 => OpIn::SetFace { t, obj: maybe(rng, &of_kind(objs, kind::FACE), 0.3) },
        26 => OpIn::SetIntersectData {
            t,
            s1: maybe(rng, &surfs, 0.2),
            s2: maybe(rng, &surfs, 0.2),
            uv2: maybe(rng, &curves, 0.3),
            current: rng.chance(0.7),
            ti: maybe(rng, &of_kind(objs, kind::OTHER), 0.5),
        },
        27 => OpIn::SetIsCurveCurrent { t, b: rng.chance(0.5) },
        28 => match rng.below(5) {
            0 => OpIn::SetIgnoreTangency { t, b: rng.chance(0.5) },
            1 => OpIn::SetIsCurveOwned { t, b: rng.chance(0.5) },
            2 => OpIn::SetOkToSetTol { t, b: rng.chance(0.5) },
            3 => OpIn::SetTgtLoopsOnly { t, b: rng.chance(0.5) },
            _ => OpIn::SetFilletData {
                t,
                obj: maybe(rng, &of_kind(objs, kind::OTHER), 0.3),
                b: rng.chance(0.7),
            },
        },
        29 => OpIn::AddTgtLoop { t, obj: pick(rng, &of_kind(objs, kind::LOOP)) },
        30 => OpIn::SetSrcTol { t, tol: gen_tol(rng) },
        31 => {
            if rng.chance(0.5) {
                OpIn::SetUvCurve1 { t, obj: maybe(rng, &curves, 0.3) }
            } else {
                OpIn::SetUvCurve2 { t, obj: maybe(rng, &curves, 0.3) }
            }
        }
        32 => OpIn::SubInterval { t, j },
        33..=34 => OpIn::ClassifyCrvLoc { t, j, w, prm: rng.uniform(-2.0, 6.0) },
        35 => OpIn::SetPcParams { t, mids: rng.chance(0.5) },
        36 => OpIn::SqueezeEnd { t, j },
        37 => OpIn::IsReferenced { t, obj: maybe(rng, &all, 0.1) },
        38 => match rng.below(4) {
            0 => OpIn::MakeConsistent { t },
            1 => OpIn::Type { t, types: vec![12312, 11001, 12011, 12308, 0, 16500] },
            2 => OpIn::SrcTol { t },
            _ => OpIn::ObjDim { t, obj: maybe(rng, &all, 0.1) },
        },
        _ => OpIn::IvlTols { t, j },
    }
}

/// A random UV point on surface `s` of the pool (its natural domain, sometimes outside).
fn surf_uv(rng: &mut Rng, obj: &ObjIn) -> [f64; 2] {
    match obj {
        ObjIn::Bsurf(s) => {
            let lim = |k: &[f64]| (k.first().copied().unwrap_or(0.0), k.last().copied().unwrap_or(1.0));
            let (u0, u1) = lim(&s.u);
            let (v0, v1) = lim(&s.v);
            let ext = if rng.chance(0.1) { 0.2 } else { 0.0 };
            [
                rng.uniform(u0 - ext * (u1 - u0), u1 + ext * (u1 - u0)),
                rng.uniform(v0 - ext * (v1 - v0), v1 + ext * (v1 - v0)),
            ]
        }
        _ => [rng.uniform(-5.0, 5.0), rng.uniform(-5.0, 5.0)],
    }
}

/// UV of point `p` on the plane `(o, n)` as `SmPlane(O, N)` parameterizes it.
fn plane_uv(o: [f64; 3], n: [f64; 3], p: [f64; 3]) -> [f64; 2] {
    let pl = Plane::from_normal(v3(o), v3(n));
    let q = pl.project_point_to_uv_domain(v3(p));
    [q.x, q.y]
}

/// A surf/surf/curve setup: two planes through a common line, a piecewise-C0 cubic near
/// that line (or another curve), the UV points of a point on the line.
fn gen_xsect_setup(rng: &mut Rng, objs: &mut Vec<ObjIn>) -> (usize, [usize; 2], [[f64; 2]; 2], f64) {
    let o = rp(rng, 5.0);
    let d = dir(rng);
    let n1 = norm(cross(d, dir(rng)));
    let n2 = if rng.chance(0.1) {
        n1 // tangent planes
    } else {
        norm(cross(d, n1))
    };
    let len = rng.uniform(1.0, 20.0);
    let off = *rng.choose(&[1e-7, 1e-5, 1e-4, 1e-3, 1e-2]).unwrap_or(&1e-3);
    let c = match rng.below(10) {
        0 => gen_curve(rng),
        _ => CurveIn::Bspline(gen_xsect_cubic(rng, o, d, len, off)),
    };
    objs.push(ObjIn::Curve(c));
    let ci = objs.len() - 1;
    objs.push(ObjIn::Plane { o, n: n1 });
    objs.push(ObjIn::Plane { o, n: n2 });
    let s = [objs.len() - 2, objs.len() - 1];
    let f = rng.uniform(-0.1, 1.1);
    let es = *rng.choose(&[0.0, 1e-6, 1e-3]).unwrap_or(&0.0);
    let e = rp(rng, es);
    let p = [o[0] + f * len * d[0] + e[0], o[1] + f * len * d[1] + e[1], o[2] + f * len * d[2] + e[2]];
    let uv = [plane_uv(o, n1, p), plane_uv(o, n2, p)];
    (ci, s, uv, f)
}

#[allow(clippy::too_many_lines)]
fn gen_script(rng: &mut Rng) -> Script {
    if rng.chance(0.08) {
        if let Some(s) = gen_face_script(rng) {
            return s;
        }
    }
    let mut objects = gen_objects(rng);
    let mode = rng.below(20);
    let mut ops = Vec::new();
    let mut sizes = [0usize; 2];
    let topo = rng.chance(0.15);
    // set up both classifications most of the time
    for (t, size) in sizes.iter_mut().enumerate() {
        if rng.chance(0.8) {
            let n = 1 + rng.below(4) as usize;
            ops.push(OpIn::SetSize { t, n });
            *size = n;
            let curves = of_kind(&objects, kind::CURVE);
            ops.push(OpIn::SetCurve { t, obj: pick(rng, &curves), owned: rng.chance(0.2) });
            if rng.chance(0.7) {
                ops.push(OpIn::SetSrcTol { t, tol: gen_tol(rng) });
            }
            let mut a = rng.uniform(-1.0, 1.0);
            for j in 0..n {
                let l = rng.uniform(0.1, 2.0);
                ops.push(OpIn::IvlSet { t, j, a, b: a + l });
                a += l;
                for w in 0..3 {
                    if rng.chance(0.6) {
                        let (class, obj) = gen_class(rng, &objects, topo);
                        ops.push(OpIn::PcSetClass { t, j, w, class, obj });
                    }
                }
            }
        }
    }
    match mode {
        // classification containers
        0..=9 => {
            for _ in 0..(2 + rng.below(14)) {
                let t = rng.below(2) as usize;
                let size = sizes.get(t).copied().unwrap_or(0);
                let op = gen_container_op(rng, &objects, t, size, topo);
                if let Some(slot) = sizes.get_mut(t) {
                    match &op {
                        OpIn::SetSize { n, .. } => *slot = *n,
                        OpIn::RemoveAt { .. } => *slot = slot.saturating_sub(1),
                        _ => {}
                    }
                }
                ops.push(op);
            }
        }
        // sm_SetXSectCurveThroughPoint, sm_ApplyPointSolution
        10..=14 => {
            let (ci, s, uv, f) = gen_xsect_setup(rng, &mut objects);
            let t = rng.below(2) as usize;
            let prm = rng.uniform(-1.0, 1.0) + 5.0 * f;
            if rng.chance(0.5) {
                let mut srf = vec![Some(s[0]), Some(s[1])];
                let mut uvs = vec![uv[0], uv[1]];
                match rng.below(10) {
                    0 => {
                        srf.truncate(1);
                        uvs.truncate(1);
                    }
                    1 => {
                        srf.push(Some(s[0]));
                        uvs.push(uv[0]);
                    }
                    2 => uvs.push(uv[1]),
                    3 => {
                        // the B-spline surface of the pool as a second surface
                        let bsurf = of_kind(&objects, kind::BSURF).first().copied();
                        if let Some((b, obj)) = bsurf.and_then(|b| Some((b, objects.get(b)?))) {
                            if let Some(slot) = srf.get_mut(1) {
                                *slot = Some(b);
                            }
                            let q = surf_uv(rng, obj);
                            if let Some(slot) = uvs.get_mut(1) {
                                *slot = q;
                            }
                        }
                    }
                    _ => {}
                }
                ops.push(OpIn::XsectCurve {
                    t,
                    c: Some(ci),
                    tol: gen_tol(rng),
                    uvc: Vec::new(),
                    srf,
                    uv: uvs,
                    prm,
                    dev: -7.0,
                    p: rp(rng, 10.0),
                });
            } else {
                ops.push(OpIn::SetCurve { t, obj: Some(ci), owned: false });
                ops.push(OpIn::SetSrcTol { t, tol: gen_tol(rng) });
                let use_cc = rng.chance(0.9);
                let mut srf = [Some(s[0]), Some(s[1]), None, None];
                let mut uvs = [uv[0], uv[1], [0.0, 0.0], [0.0, 0.0]];
                match rng.below(8) {
                    0 => {
                        srf = [None, None, Some(s[0]), None];
                        uvs[2] = uv[0];
                    }
                    1 => {
                        srf[2] = Some(s[1]);
                        uvs[2] = uv[1];
                    }
                    _ => {}
                }
                let emate = if rng.chance(0.2) { of_kind(&objects, kind::EDGE).first().copied() } else { None };
                ops.push(OpIn::Apply {
                    t,
                    use_cc,
                    edge: None,
                    emate,
                    srf,
                    uv: uvs,
                    sol: [prm, rng.uniform(-1.0, 1.0), rng.uniform(0.0, 1e-3)],
                    sss: rp(rng, 10.0),
                });
            }
            // the edited curve's classification
            if rng.chance(0.5) {
                ops.push(OpIn::ClassifyCrvLoc { t: 0, j: 0, w: 0, prm });
            }
        }
        // angle, tolerance pair, touches, dimensions, types
        15..=17 => {
            let curves = of_kind(&objects, kind::CURVE);
            let surfs: Vec<usize> = of_kind(&objects, kind::PLANE)
                .into_iter()
                .chain(of_kind(&objects, kind::BSURF))
                .collect();
            let all: Vec<usize> = (0..objects.len()).collect();
            for _ in 0..=rng.below(6) {
                let t = rng.below(2) as usize;
                let op = match rng.below(6) {
                    // sm_ComputeFacePointClass on a bare face (a surface, no loops)
                    5 => OpIn::FacePointClass {
                        t,
                        f: pick(rng, &of_kind(&objects, kind::FACE)),
                        p: rp(rng, 10.0),
                        tol: *rng.choose(&[1e-5, 1e-4, 1e-3, 1e-6, 0.05]).unwrap_or(&1e-5),
                    },
                    0 | 1 => {
                        let c1 = maybe(rng, &curves, 0.05);
                        let c2 = if rng.chance(0.2) { c1 } else { maybe(rng, &curves, 0.05) };
                        OpIn::Angle {
                            t,
                            c1,
                            t1: rng.uniform(-1.0, 6.0),
                            c2,
                            t2: rng.uniform(-1.0, 6.0),
                            dev: rng.uniform(0.0, 1e-3),
                        }
                    }
                    2 => {
                        // half the pairs take a fresh UV curve on a surface, so the
                        // MapTo2d case (2D curve with m_cpSurface1) is well covered
                        let (c, s) = if rng.chance(0.5) {
                            let s = pick(rng, &surfs);
                            let uvc = gen_uv_line(rng, s.and_then(|i| objects.get(i)));
                            objects.push(ObjIn::Curve(CurveIn::Bspline(uvc)));
                            (Some(objects.len() - 1), s)
                        } else {
                            (pick(rng, &curves), maybe(rng, &surfs, 0.6))
                        };
                        OpIn::TolPair {
                            t,
                            c,
                            s,
                            p1: rng.uniform(-1.0, 6.0),
                            tol1: gen_tol(rng),
                            p2: rng.uniform(-1.0, 6.0),
                            tol2: gen_tol(rng),
                        }
                    }
                    3 => {
                        let nt = 2 * rng.below(6) as usize;
                        let loops = of_kind(&objects, kind::LOOP);
                        let touches = (0..nt)
                            .map(|_| TouchIn {
                                c: maybe(rng, &loops, 0.1),
                                dir: rng.below(9) as i32,
                                li: rng.below(4),
                                prm: rng.uniform(0.0, 1.0),
                                pi: rng.below(8),
                                pc: maybe(rng, &all, 0.5),
                            })
                            .collect();
                        if rng.chance(0.5) {
                            OpIn::TouchWinding { t, touches }
                        } else {
                            OpIn::TouchConnected { t, c: maybe(rng, &loops, 0.1), touches }
                        }
                    }
                    _ => OpIn::Gaps {
                        t,
                        cp: rp(rng, 5.0),
                        ep: rp(rng, 5.0),
                        sol: [rng.uniform(0.0, 1.0), rng.uniform(0.0, 1.0)],
                        pairs: if rng.chance(0.8) {
                            Vec::new()
                        } else {
                            vec![(pick(rng, &surfs), None)]
                        },
                        count: rng.below(3) as usize,
                    },
                };
                ops.push(op);
            }
        }
        // sm_CullOrRefineCCIIn3d
        _ => {
            let x = dir(rng);
            let y = norm(cross(x, dir(rng)));
            let sz = rng.uniform(2.0, 20.0);
            let o = rp(rng, 3.0);
            let bump = rng.uniform(0.0, 0.5);
            let srf = gen_surface(rng, o, x, y, sz, bump);
            let (u0, u1) = (srf.u.first().copied().unwrap_or(0.0), srf.u.last().copied().unwrap_or(1.0));
            let (v0, v1) = (srf.v.first().copied().unwrap_or(0.0), srf.v.last().copied().unwrap_or(1.0));
            objects.push(ObjIn::Bsurf(srf));
            let si = objects.len() - 1;
            // a 2D B-spline across the domain
            let pa = [rng.uniform(u0, u1), rng.uniform(v0, v1)];
            let pb = [rng.uniform(u0, u1), rng.uniform(v0, v1)];
            let deg = 1 + rng.below(2) as usize;
            let cnt = deg + 1 + rng.below(2) as usize;
            let uvc = BSplineIn {
                dim: 2,
                oob: false,
                cpts: (0..cnt)
                    .map(|i| {
                        let f = i as f64 / (cnt - 1) as f64;
                        [
                            pa[0] + f * (pb[0] - pa[0]) + rng.uniform(-0.05, 0.05) * (u1 - u0),
                            pa[1] + f * (pb[1] - pa[1]) + rng.uniform(-0.05, 0.05) * (v1 - v0),
                            NOZ,
                            NOW,
                        ]
                    })
                    .collect(),
                p: deg,
                u: {
                    let mut k = vec![0.0; deg + 1];
                    for i in 1..(cnt - deg) {
                        k.push(i as f64 / (cnt - deg) as f64);
                    }
                    k.extend(vec![1.0; deg + 1]);
                    k
                },
            };
            objects.push(ObjIn::Curve(CurveIn::Bspline(uvc)));
            let ui = objects.len() - 1;
            let c2 = CurveIn::Line(LineIn {
                p: rp(rng, 5.0),
                v: rp(rng, 3.0),
                domain: [0.0, rng.uniform(1.0, 10.0)],
                scale: 1.0,
                inside_out: false,
            });
            objects.push(ObjIn::Curve(if rng.chance(0.5) { c2 } else { gen_curve(rng) }));
            let c2i = objects.len() - 1;
            let n = rng.below(6) as usize;
            let sols = (0..n)
                .map(|_| {
                    let ty = *rng.choose(&[1usize, 1, 1, 2, 2, 0, 4]).unwrap_or(&1);
                    SolIn {
                        ty,
                        s: [rng.uniform(0.0, 1.0), rng.uniform(0.0, 5.0)],
                        e: [rng.uniform(0.0, 1.0), rng.uniform(0.0, 5.0)],
                        value: rng.uniform(0.0, 0.5),
                    }
                })
                .collect();
            ops.push(OpIn::Cull {
                t: 0,
                s: Some(if rng.chance(0.1) { of_kind(&objects, kind::PLANE).first().copied().unwrap_or(si) } else { si }),
                uvc: Some(ui),
                ivl1: [0.0, 1.0],
                c2: Some(c2i),
                ivl2: [0.0, 10.0],
                tol: *rng.choose(&[1e-6, 1e-3, 0.1, 1.0, 5.0]).unwrap_or(&0.1),
                sols,
            });
        }
    }
    Script { objects, face: None, ops }
}

/// A script over a real one-face B-rep for `sm_MakeConsistentClassifications`: a
/// classification along a line through two corners of the face whose interiors classify to
/// its edges and whose ends to its vertices, consistent with the edges or not.
fn gen_face_script(rng: &mut Rng) -> Option<Script> {
    let face = (0..8)
        .map(|_| gen_face(rng))
        .find(|f| matches!(f.loops, Some(LoopsIn::Edges { .. })))?;
    let corners: Vec<[f64; 3]> = match face.loops.as_ref() {
        Some(LoopsIn::Edges { loops }) => loops.iter().flatten().copied().collect(),
        _ => Vec::new(),
    };
    let mut objects = gen_objects(rng);
    let i = rng.below(corners.len() as u64) as usize;
    let a = corners.get(i).copied()?;
    let c = corners.get((i + 1) % corners.len()).copied()?;
    let line = objects.len();
    objects.push(ObjIn::Curve(CurveIn::Line(LineIn {
        p: a,
        v: [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        domain: [0.0, 1.0],
        scale: 1.0,
        inside_out: false,
    })));
    let n_obj = objects.len();
    let kinds = topology_kinds(&face);
    let real = |k: usize| -> Vec<usize> {
        kinds.iter().enumerate().filter(|(_, &x)| x == k).map(|(j, _)| n_obj + j).collect()
    };
    let (edges, vertices) = (real(kind::EDGE), real(kind::VERTEX));
    let mut ops = Vec::new();
    for t in 0..2 {
        if t == 1 && !rng.chance(0.3) {
            continue;
        }
        let n = 1 + rng.below(3) as usize;
        ops.push(OpIn::SetSize { t, n });
        ops.push(OpIn::SetCurve { t, obj: Some(line), owned: false });
        if rng.chance(0.7) {
            ops.push(OpIn::SetSrcTol { t, tol: gen_tol(rng) });
        }
        let cuts: Vec<f64> = (0..=n).map(|j| j as f64 / n as f64).collect();
        for j in 0..n {
            let lo = cuts.get(j).copied().unwrap_or(0.0);
            let hi = cuts.get(j + 1).copied().unwrap_or(1.0);
            ops.push(OpIn::IvlSet { t, j, a: lo, b: hi });
            if rng.chance(0.9) {
                ops.push(OpIn::PcSetClass { t, j, w: 1, class: 103, obj: pick(rng, &edges) });
            }
            for w in [0, 2] {
                if rng.chance(0.75) {
                    ops.push(OpIn::PcSetClass { t, j, w, class: 104, obj: pick(rng, &vertices) });
                }
            }
        }
    }
    // sm_ComputeFacePointClass over the face (the first topology object): points on its
    // corners, edges and interior, lifted off its surface, and strays. Not on the heal.face_props
    // degenerate domain [0, 0, t, t] with t = 1e-300: the shim rejects the op there (single-point
    // domain) and would drop the whole script with its other ops.
    if face.domain[2] - face.domain[0] > 1e-200 && rng.chance(0.6) {
        let n = corners.len() as f64;
        let centroid = corners.iter().fold([0.0; 3], |s, c| [s[0] + c[0], s[1] + c[1], s[2] + c[2]]);
        let centroid = [centroid[0] / n, centroid[1] / n, centroid[2] / n];
        let mid = [(a[0] + c[0]) / 2.0, (a[1] + c[1]) / 2.0, (a[2] + c[2]) / 2.0];
        for _ in 0..=rng.below(2) {
            let mut p = match rng.below(5) {
                0 => a,
                1 => mid,
                2 => centroid,
                3 => rp(rng, 3.0),
                _ => c,
            };
            if rng.chance(0.3) {
                p[2] += *rng.choose(&[1e-7, 1e-4, 0.05, -0.05]).unwrap_or(&1e-4);
            }
            let tol = *rng.choose(&[1e-5, 1e-4, 1e-3, 1e-6, 0.05]).unwrap_or(&1e-5);
            ops.push(OpIn::FacePointClass { t: 0, f: Some(n_obj), p, tol });
        }
    }
    for _ in 0..=rng.below(2) {
        ops.push(OpIn::MakeConsistent { t: 0 });
    }
    Some(Script { objects, face: Some(face), ops })
}

/// Appends the topology of `face`'s one-face B-rep to the pool, in the shim's order.
pub(crate) fn add_face(k: &Kernel, pool: &mut Pool, face: &FaceIn) -> Result<(), HarnessError> {
    let (mut b, f) = face_brep(k, face)?;
    // the down face use's loops, so that edge mates (an edge's end vertex) exist as upstream
    hfp::add_down_side(&mut b, f)?;
    let first = pool.handles.len();
    let mut entities = Vec::new();
    for (e, kd) in topology_entities(&b, f)? {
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
        pool.kinds.push(kd);
        entities.push(e);
    }
    pool.topo = Some(PoolTopology { brep: b, first, entities });
    Ok(())
}

// ---- input contract ---------------------------------------------------------------------

/// What a script's ops may know about a pool object.
pub(crate) struct ContractPool {
    pub(crate) kinds: Vec<usize>,
    /// Script objects first, then the one-face B-rep's topology (`real`).
    pub(crate) n_script: usize,
    /// Per object: `(is a B-spline curve, curve dimension)` (`(false, 0)` for others).
    pub(crate) curves: Vec<(bool, u64)>,
    /// Per object: an edge has a curve, a face a surface (true for every other object).
    pub(crate) geometry: Vec<bool>,
}

impl ContractPool {
    pub(crate) fn new(objects: &[ObjIn], face: Option<&FaceIn>) -> Self {
        Self::with_extra_curves(objects, 0, face)
    }

    /// The pool with `extra` 3D curves (curves on surfaces) between the objects and the
    /// face's topology.
    pub(crate) fn with_extra_curves(objects: &[ObjIn], extra: usize, face: Option<&FaceIn>) -> Self {
        let mut kinds: Vec<usize> = objects.iter().map(obj_kind).collect();
        let mut curves: Vec<(bool, u64)> = objects
            .iter()
            .map(|o| match o {
                ObjIn::Curve(c) => curve_shape(c),
                _ => (false, 0),
            })
            .collect();
        let mut geometry: Vec<bool> = objects
            .iter()
            .map(|o| match o {
                ObjIn::Edge(c) => c.is_some(),
                ObjIn::Face(s) => s.is_some(),
                _ => true,
            })
            .collect();
        kinds.extend(std::iter::repeat_n(kind::CURVE, extra));
        curves.extend(std::iter::repeat_n((false, 3), extra));
        geometry.extend(std::iter::repeat_n(true, extra));
        let n_script = kinds.len();
        if let Some(f) = face {
            let topo = topology_kinds(f);
            curves.extend(topo.iter().map(|_| (false, 0)));
            geometry.extend(topo.iter().map(|_| true));
            kinds.extend(topo);
        }
        Self { kinds, n_script, curves, geometry }
    }

    /// The shim's `Pool::get`: `None` (the object, or none) is fine, an index out of range
    /// or of a kind not in `want` (any kind for an empty `want`) is not.
    pub(crate) fn get(&self, i: Option<usize>, want: &[usize]) -> bool {
        match i {
            None => true,
            Some(i) => self.kinds.get(i).is_some_and(|k| want.is_empty() || want.contains(k)),
        }
    }

    pub(crate) fn kind(&self, i: Option<usize>) -> Option<usize> {
        i.and_then(|i| self.kinds.get(i).copied())
    }

    /// `i` is set, of a kind in `want` and has its geometry (an edge's curve, a face's
    /// surface).
    pub(crate) fn with_geometry(&self, i: Option<usize>, want: &[usize]) -> bool {
        i.is_some_and(|i| self.get(Some(i), want) && self.geometry.get(i) == Some(&true))
    }

    pub(crate) fn is_real(&self, i: Option<usize>) -> bool {
        i.is_some_and(|i| i >= self.n_script && i < self.kinds.len())
    }
}

/// `(is a B-spline curve, dimension)` of a pool curve.
pub(crate) fn curve_shape(c: &CurveIn) -> (bool, u64) {
    match c {
        CurveIn::Bspline(b) => (true, b.dim),
        CurveIn::Hermite(h) => (false, h.dim),
        CurveIn::Line(_) | CurveIn::Conic(_) => (false, 3),
    }
}

/// A point classification as far as the inputs decide it (`None`: an op the kernel ran
/// may have changed it).
#[derive(Clone, Copy, Default)]
pub(crate) struct ContractPc {
    pub(crate) obj: Option<usize>,
    pub(crate) class: i32,
    pub(crate) sss: bool,
}

/// An interval of a classification: its three point classifications and its owner
/// (`Some(t)` classification `t`).
#[derive(Clone, Copy, Default)]
pub(crate) struct ContractIvl {
    pub(crate) pcs: [Option<ContractPc>; 3],
    pub(crate) owner: Option<usize>,
}

impl ContractIvl {
    pub(crate) fn fresh() -> Self {
        let pc = Some(ContractPc { obj: None, class: 100, sss: false });
        Self { pcs: [pc; 3], owner: None }
    }
}

/// A classification as far as the inputs decide it.
#[derive(Clone, Default)]
pub(crate) struct ContractCc {
    pub(crate) ivls: Vec<ContractIvl>,
    pub(crate) allocated: bool,
    /// The classification curve (a pool index).
    pub(crate) curve: Option<usize>,
}

impl ContractCc {
    /// `SetSize(n)` of classification `t`: fresh intervals when nothing is allocated, else
    /// reset ones; the classification owns them.
    pub(crate) fn set_size(&mut self, t: usize, n: usize) {
        let ivl = ContractIvl { owner: Some(t), ..ContractIvl::fresh() };
        if n == 0 {
            self.ivls.clear();
            self.allocated = false;
        } else if !self.allocated {
            self.ivls = vec![ivl; n];
            self.allocated = true;
        } else {
            self.ivls.resize(n, ivl);
        }
    }

    /// `RemoveAt(j)` on a non-empty classification: past the end it drops the last.
    pub(crate) fn remove_at(&mut self, j: usize) {
        if j < self.ivls.len() {
            self.ivls.remove(j);
        } else {
            self.ivls.pop();
        }
    }
}

/// The class code's pool kind (`SetClassObject`): `Ok(None)` for no object, `Err` for a
/// code the shim does not take.
pub(crate) fn kind_of_class(c: i32) -> Result<Option<usize>, ()> {
    Ok(Some(match c {
        100 | 110 => return Ok(None),
        102 => kind::FACE,
        103 => kind::EDGE,
        104 => kind::VERTEX,
        105 => kind::POINT,
        106 => kind::CURVE,
        107 => kind::BSURF,
        _ => return Err(()),
    }))
}

/// Whether `pc` may be given to `ComputePointParameters` (not a point or stand-in).
pub(crate) fn computable(pool: &ContractPool, pc: &ContractPc) -> bool {
    !matches!(pool.kind(pc.obj), Some(kind::POINT | kind::LOOP | kind::OTHER))
}

/// Whether a script keeps the input contract of the C++ reference wrapper: the run-time
/// checks of its shim, evaluated on the script's inputs alone (an op whose effect depends
/// on what the kernel computes leaves the state it may change undecided, and an undecided
/// check passes). Inputs outside the contract are undefined upstream.
fn keeps_contract(s: &Script) -> bool {
    s.face.as_ref().is_none_or(face_keeps_contract) && contract_breach(s).is_none()
}

/// The first op of `s` outside the contract.
fn contract_breach(s: &Script) -> Option<usize> {
    let pool = ContractPool::new(&s.objects, s.face.as_ref());
    let mut ccs = [ContractCc::default(), ContractCc::default()];
    s.ops.iter().position(|x| !contract_op(&pool, &mut ccs, x))
}

fn contract_op(pool: &ContractPool, ccs: &mut [ContractCc; 2], x: &OpIn) -> bool {
    use kind::{BSURF, CURVE, EDGE, FACE, LOOP, OTHER, PLANE, POINT};
    let (_, t) = op_code(x);
    if t > 1 {
        return false;
    }
    let [c0, c1] = ccs;
    let (cc, other) = if t == 0 { (c0, c1) } else { (c1, c0) };
    let size = cc.ivls.len();
    let other_size = other.ivls.len();
    let srf = [PLANE, BSURF];
    match x {
        OpIn::SetSize { n, .. } => {
            if *n > 64 {
                return false;
            }
            cc.set_size(t, *n);
        }
        OpIn::RemoveAt { j, .. } => {
            if size == 0 || *j > 64 {
                return false;
            }
            cc.remove_at(*j);
        }
        OpIn::IvlSet { j, .. } | OpIn::IvlSetMin { j, .. } | OpIn::IvlSetMax { j, .. } => {
            if *j >= size {
                return false;
            }
        }
        OpIn::IvlReset { j, .. } => {
            let Some(ivl) = cc.ivls.get_mut(*j) else { return false };
            ivl.pcs = ContractIvl::fresh().pcs;
        }
        OpIn::IvlAssign { j, k, .. } => {
            if *j >= size || *k >= other_size {
                return false;
            }
            let (Some(src), Some(dst)) = (other.ivls.get(*k).copied(), cc.ivls.get_mut(*j)) else {
                return false;
            };
            *dst = src;
        }
        OpIn::IvlNew { j, owner, .. } => {
            let Some(ivl) = cc.ivls.get_mut(*j) else { return false };
            *ivl = ContractIvl { owner: owner.then_some(t), ..ContractIvl::fresh() };
        }
        OpIn::PcSetClass { j, w, class, obj, .. } => {
            if *j >= size || *w > 2 {
                return false;
            }
            let Ok(want) = kind_of_class(*class) else { return false };
            if !pool.get(*obj, &[]) {
                return false;
            }
            if let Some(k) = pool.kind(*obj) {
                if !(Some(k) == want || (want == Some(BSURF) && k == PLANE)) {
                    return false;
                }
            }
            if let Some(Some(pc)) = cc.ivls.get_mut(*j).and_then(|i| i.pcs.get_mut(*w)) {
                pc.class = *class;
                pc.obj = *obj;
            }
        }
        OpIn::PcSetSss { j, w, .. } => {
            if *j >= size || *w > 2 {
                return false;
            }
            if let Some(Some(pc)) = cc.ivls.get_mut(*j).and_then(|i| i.pcs.get_mut(*w)) {
                pc.sss = true;
            }
        }
        OpIn::PcSetT { j, w, .. }
        | OpIn::PcSetUv { j, w, .. }
        | OpIn::PcSetGap { j, w, .. }
        | OpIn::PcSetPresnap { j, w, .. }
        | OpIn::PcSetSrcTol { j, w, .. } => {
            if *j >= size || *w > 2 {
                return false;
            }
        }
        OpIn::SetCurve { obj, .. } => {
            if !pool.get(*obj, &[CURVE]) {
                return false;
            }
            cc.curve = *obj;
        }
        OpIn::SetSurface1 { obj, .. } | OpIn::SetSurface2 { obj, .. } => {
            return pool.get(*obj, &srf);
        }
        OpIn::SetFace { obj, .. } => return pool.get(*obj, &[FACE]),
        OpIn::SetIntersectData { s1, s2, uv2, ti, .. } => {
            return pool.get(*s1, &srf)
                && pool.get(*s2, &srf)
                && pool.get(*uv2, &[CURVE])
                && pool.get(*ti, &[OTHER]);
        }
        OpIn::SetFilletData { obj, .. } => return pool.get(*obj, &[OTHER]),
        OpIn::AddTgtLoop { obj, .. } => return obj.is_some() && pool.get(*obj, &[LOOP]),
        OpIn::SetUvCurve1 { obj, .. } | OpIn::SetUvCurve2 { obj, .. } => {
            return pool.get(*obj, &[CURVE]);
        }
        OpIn::SubInterval { j, .. } | OpIn::SqueezeEnd { j, .. } => return *j < size,
        OpIn::ClassifyCrvLoc { j, w, .. } => {
            if *j >= size || *w > 2 {
                return false;
            }
            if let Some(pc) = cc.ivls.get(*j).and_then(|i| i.pcs.get(*w)).copied().flatten() {
                if !pc.sss && cc.curve.is_none() {
                    return false;
                }
            }
        }
        OpIn::SetPcParams { mids, .. } => {
            if size > 0 && cc.curve.is_none() {
                return false;
            }
            let ok = |pc: &Option<ContractPc>| pc.is_none_or(|pc| computable(pool, &pc));
            if !cc.ivls.iter().all(|i| ok(&i.pcs[0]) && ok(&i.pcs[2]) && (!*mids || ok(&i.pcs[1]))) {
                return false;
            }
        }
        OpIn::IsReferenced { obj, .. } | OpIn::ObjDim { obj, .. } => {
            if !pool.get(*obj, &[]) {
                return false;
            }
            if matches!(x, OpIn::ObjDim { .. }) && pool.kind(*obj) == Some(POINT) {
                return false;
            }
        }
        OpIn::MakeConsistent { .. } => {
            let curve_3d = cc.curve.is_some_and(|c| pool.curves.get(c).is_some_and(|s| s.1 == 3));
            for ivl in &cc.ivls {
                let Some(mid) = ivl.pcs[1] else { continue };
                if mid.class != 103 {
                    continue;
                }
                for end in [ivl.pcs[0], ivl.pcs[2]].into_iter().flatten() {
                    if end.class == 104 && !(pool.is_real(mid.obj) && pool.is_real(end.obj)) {
                        return false;
                    }
                }
                if !curve_3d {
                    return false;
                }
            }
            // the consistency edits change point classifications
            for ivl in &mut cc.ivls {
                ivl.pcs = [None; 3];
            }
        }
        OpIn::Type { types, .. } => return types.len() <= 8,
        OpIn::IvlTols { j, .. } => {
            let Some(ivl) = cc.ivls.get(*j) else { return false };
            if let Some(mid) = ivl.pcs[1] {
                if pool.kind(mid.obj) == Some(POINT) {
                    return false;
                }
            }
            if ivl.owner != Some(t) {
                return false;
            }
        }
        OpIn::XsectCurve { c, uvc, srf: srfs, uv, .. } => {
            if c.is_none() || !pool.get(*c, &[CURVE]) || uvc.len() > 8 || srfs.len() > 8 || uv.len() > 8 {
                return false;
            }
            let uv_ok = |u: &Option<usize>| {
                u.is_some_and(|u| pool.get(Some(u), &[CURVE]) && pool.curves.get(u) == Some(&(true, 2)))
            };
            if !uvc.iter().all(uv_ok) || !srfs.iter().all(|s| s.is_some() && pool.get(*s, &srf)) {
                return false;
            }
            if srfs.len() >= 2 && uv.len() < 2 {
                return false;
            }
        }
        OpIn::Apply { use_cc, edge, emate, srf: srfs, .. } => {
            if !pool.get(*edge, &[EDGE]) || !pool.get(*emate, &[EDGE]) || !srfs.iter().all(|s| pool.get(*s, &srf)) {
                return false;
            }
            let src = *use_cc && cc.curve.is_some();
            let edge_eval = (edge.is_some() || emate.is_some()) && srfs[2].is_some();
            if src && (srfs[0].is_none() != srfs[1].is_none()) {
                return false;
            }
            if src && srfs[0].is_none() && edge_eval {
                return false;
            }
            if edge.is_some() {
                return false;
            }
        }
        OpIn::Angle { c1, c2, .. } => return pool.get(*c1, &[CURVE]) && pool.get(*c2, &[CURVE]),
        OpIn::Cull { s, uvc, c2, sols, .. } => {
            return s.is_some()
                && uvc.is_some()
                && c2.is_some()
                && pool.get(*s, &srf)
                && pool.get(*uvc, &[CURVE])
                && pool.get(*c2, &[CURVE])
                && sols.len() <= 16
                && uvc.is_some_and(|u| pool.curves.get(u).is_some_and(|c| c.1 == 2));
        }
        OpIn::TolPair { c, s, .. } => return c.is_some() && pool.get(*c, &[CURVE]) && pool.get(*s, &srf),
        OpIn::Gaps { pairs, .. } => {
            return pairs.len() <= 8
                && pairs
                    .iter()
                    .all(|(s, u)| s.is_some() && pool.get(*s, &srf) && pool.get(*u, &[CURVE]));
        }
        OpIn::TouchConnected { c, touches, .. } => {
            return pool.get(*c, &[]) && touches_ok(pool, touches);
        }
        OpIn::TouchWinding { touches, .. } => {
            return touches_ok(pool, touches) && touches.len() % 2 == 0;
        }
        OpIn::EdgeThrough { e, srf: srfs, .. } => {
            return pool.with_geometry(*e, &[EDGE]) && srfs.iter().all(|x| x.is_some() && pool.get(*x, &srf));
        }
        OpIn::CciGeometry { e, .. } => return e.is_some() && pool.get(*e, &[EDGE]),
        OpIn::FacePointClass { f, .. } => {
            return pool.with_geometry(*f, &[FACE]);
        }
        OpIn::SetIsCurveCurrent { .. }
        | OpIn::SetIgnoreTangency { .. }
        | OpIn::SetIsCurveOwned { .. }
        | OpIn::SetOkToSetTol { .. }
        | OpIn::SetTgtLoopsOnly { .. }
        | OpIn::SetSrcTol { .. }
        | OpIn::SrcTol { .. } => {}
    }
    true
}

fn touches_ok(pool: &ContractPool, touches: &[TouchIn]) -> bool {
    touches.len() <= 64 && touches.iter().all(|t| pool.get(t.c, &[]) && pool.get(t.pc, &[]))
}

// ---- fixtures built in code ---------------------------------------------------------------

/// Edge cases: empty / huge-scale / tiny-scale classifications, boundary indices, every
/// winding orientation, degenerate tangents.
fn edge_cases() -> Vec<(String, Value)> {
    let mut out = Vec::new();
    let line = |p: [f64; 3], v: [f64; 3], d: [f64; 2]| {
        ObjIn::Curve(CurveIn::Line(LineIn { p, v, domain: d, scale: 1.0, inside_out: false }))
    };
    for (name, scale) in [("unit", 1.0), ("huge", 1e5), ("tiny", 1e-5)] {
        let objs = vec![
            line([0.0, 0.0, 0.0], [scale, 0.0, 0.0], [0.0, 1.0]),
            ObjIn::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 0.0, 1.0] },
            ObjIn::Point([scale, scale, 0.0]),
            ObjIn::Loop,
            ObjIn::Other,
        ];
        let ops = vec![
            OpIn::SrcTol { t: 0 },
            OpIn::Type { t: 0, types: vec![12312, 11001, 0] },
            OpIn::SetSize { t: 0, n: 0 },
            OpIn::SetSize { t: 0, n: 3 },
            OpIn::IvlTols { t: 0, j: 2 },
            OpIn::SetCurve { t: 0, obj: Some(0), owned: true },
            OpIn::SetSrcTol { t: 0, tol: 1e-5 * scale },
            OpIn::IvlSet { t: 0, j: 0, a: 0.0, b: 0.25 },
            OpIn::IvlSet { t: 0, j: 1, a: 0.25, b: 0.75 },
            OpIn::IvlSet { t: 0, j: 2, a: 0.75, b: 1.0 },
            OpIn::IvlSetMin { t: 0, j: 1, v: 0.8 },
            OpIn::IvlSetMin { t: 0, j: 1, v: 0.3 },
            OpIn::IvlSetMax { t: 0, j: 1, v: 0.2 },
            OpIn::IvlSetMax { t: 0, j: 1, v: 0.75 },
            OpIn::PcSetClass { t: 0, j: 0, w: 0, class: 107, obj: Some(1) },
            OpIn::PcSetClass { t: 0, j: 0, w: 2, class: 106, obj: Some(0) },
            OpIn::PcSetClass { t: 0, j: 1, w: 1, class: 105, obj: Some(2) },
            OpIn::PcSetSss { t: 0, j: 2, w: 2, p: [scale, 2.0 * scale, 3.0 * scale] },
            OpIn::ClassifyCrvLoc { t: 0, j: 2, w: 2, prm: 0.5 },
            OpIn::ClassifyCrvLoc { t: 0, j: 2, w: 0, prm: 0.5 },
            OpIn::ClassifyCrvLoc { t: 0, j: 0, w: 0, prm: -3.0 },
            OpIn::SqueezeEnd { t: 0, j: 0 },
            OpIn::SqueezeEnd { t: 0, j: 2 },
            OpIn::IsReferenced { t: 0, obj: Some(0) },
            OpIn::IsReferenced { t: 0, obj: Some(4) },
            OpIn::IsReferenced { t: 0, obj: None },
            OpIn::SubInterval { t: 0, j: 2 },
            OpIn::RemoveAt { t: 0, j: 9 },
            OpIn::RemoveAt { t: 0, j: 0 },
            OpIn::SetSize { t: 0, n: 4 },
            OpIn::SetSize { t: 1, n: 1 },
            OpIn::IvlAssign { t: 1, j: 0, k: 0 },
            OpIn::IvlAssign { t: 1, j: 0, k: 1 },
            OpIn::IvlNew { t: 1, j: 0, with: true, owner: true, a: 2.0, b: 1.0 },
            OpIn::IvlNew { t: 0, j: 3, with: false, owner: true, a: 0.0, b: 0.0 },
            OpIn::IvlReset { t: 0, j: 3 },
            OpIn::SetIntersectData { t: 0, s1: Some(1), s2: Some(1), uv2: Some(0), current: false, ti: Some(4) },
            OpIn::SetUvCurve1 { t: 0, obj: Some(0) },
            OpIn::SetIsCurveCurrent { t: 0, b: true },
            OpIn::SetIsCurveCurrent { t: 0, b: false },
            OpIn::SetFilletData { t: 0, obj: Some(4), b: true },
            OpIn::AddTgtLoop { t: 0, obj: Some(3) },
            OpIn::AddTgtLoop { t: 0, obj: Some(3) },
            OpIn::SetTgtLoopsOnly { t: 0, b: true },
            OpIn::MakeConsistent { t: 0 },
            OpIn::ObjDim { t: 0, obj: Some(3) },
            OpIn::ObjDim { t: 0, obj: None },
            OpIn::SetSize { t: 0, n: 0 },
            OpIn::SetPcParams { t: 0, mids: true },
            OpIn::SetSize { t: 0, n: 2 },
            OpIn::SetPcParams { t: 0, mids: false },
        ];
        out.push((format!("edge_containers_{name}"), json!(Script { objects: objs, face: None, ops })));
    }
    // winding counts: in/out excess, out/in excess, balanced, empty
    let loop_objs = vec![ObjIn::Loop, ObjIn::Loop, ObjIn::Other];
    let tch = |c: usize, dir: i32, prm: f64| TouchIn { c: Some(c), dir, li: 0, prm, pi: 0, pc: None };
    for (name, list) in [
        ("in_out", vec![tch(0, 2, 0.1), tch(0, 4, 0.1), tch(0, 2, 0.5), tch(0, 4, 0.5)]),
        ("out_in", vec![tch(0, 4, 0.1), tch(0, 2, 0.1), tch(1, 3, 0.2), tch(1, 6, 0.2)]),
        ("balanced", vec![tch(0, 2, 0.1), tch(0, 4, 0.1), tch(1, 4, 0.5), tch(1, 2, 0.5)]),
        ("empty", vec![]),
    ] {
        let ops = vec![
            OpIn::TouchWinding { t: 0, touches: list.clone() },
            OpIn::TouchConnected { t: 0, c: Some(0), touches: list.clone() },
            OpIn::TouchConnected { t: 1, c: None, touches: list.clone() },
        ];
        out.push((format!("edge_touches_{name}"), json!(Script { objects: loop_objs.clone(), face: None, ops })));
    }
    // degenerate tangents and NULL curves for the angle
    let objs = vec![
        line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0]),
        line([0.0, 0.0, 0.0], [-1.0, 1e-9, 0.0], [0.0, 1.0]),
        ObjIn::Curve(CurveIn::Hermite(HermiteIn {
            dim: 3,
            p1: [0.0; 3],
            d1: [0.0; 3],
            p2: [0.0; 3],
            d2: [0.0; 3],
        })),
        line([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    let ops = vec![
        OpIn::Angle { t: 0, c1: Some(0), t1: 0.5, c2: Some(1), t2: 0.5, dev: 0.0 },
        OpIn::Angle { t: 0, c1: Some(0), t1: 0.5, c2: Some(3), t2: 0.5, dev: 0.0 },
        OpIn::Angle { t: 0, c1: Some(2), t1: 0.5, c2: Some(0), t2: 0.5, dev: 0.0 },
        OpIn::Angle { t: 0, c1: Some(0), t1: 0.5, c2: Some(2), t2: 0.5, dev: 0.0 },
        OpIn::Angle { t: 0, c1: None, t1: 0.5, c2: Some(2), t2: 0.5, dev: 0.0 },
        OpIn::TolPair { t: 0, c: Some(0), s: None, p1: 0.0, tol1: 1e-5, p2: 1.0, tol2: 2e-5 },
        OpIn::TolPair { t: 0, c: Some(0), s: None, p1: 0.0, tol1: USE_DEFAULT, p2: 1.0, tol2: -1e-3 },
        OpIn::Gaps { t: 0, cp: [0.0; 3], ep: [3.0, 4.0, 0.0], sol: [0.0, 0.0], pairs: vec![], count: 0 },
    ];
    out.push(("edge_angles".into(), json!(Script { objects: objs, face: None, ops })));
    // the topology helpers
    let objs = vec![
        line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0]),
        ObjIn::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 0.0, 1.0] },
        ObjIn::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 1.0, 0.0] },
        ObjIn::Edge(Some(0)),
        ObjIn::Face(Some(1)),
    ];
    for (name, op) in [
        (
            "edge_through",
            OpIn::EdgeThrough {
                t: 0,
                e: Some(3),
                p: [0.5, 0.0, 0.0],
                srf: [Some(1), Some(2)],
                uv: [[0.5, 0.0], [0.5, 0.0]],
                prm: 0.4,
            },
        ),
        ("cci_geometry", OpIn::CciGeometry { t: 0, e: Some(3) }),
        (
            "face_point_class",
            OpIn::FacePointClass { t: 0, f: Some(4), p: [0.5, 0.5, 0.0], tol: 1e-5 },
        ),
    ] {
        let ops = vec![
            OpIn::SetIntersectData { t: 0, s1: Some(1), s2: Some(2), uv2: None, current: true, ti: None },
            op,
        ];
        out.push((format!("edge_topology_{name}"), json!(Script { objects: objs.clone(), face: None, ops })));
    }
    out
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "intersect.curve_class_p1"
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

    /// Most generated scripts are not deferred.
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
        assert!(deferred * 3 < total, "{deferred} of {total} deferred");
    }
}

#[cfg(test)]
mod dump {
    use super::*;

    /// Prints how often the generated scripts reach the interesting branches of the static
    /// helpers (a debugging aid: `cargo test -p goldens --lib
    /// coverage_stats -- --ignored --nocapture`).
    #[test]
    #[ignore = "debugging aid"]
    fn coverage_stats() {
        let k = Kernel::default();
        let mut stats: std::collections::BTreeMap<String, usize> =
            std::collections::BTreeMap::default();
        let mut bump = |s: String| *stats.entry(s).or_default() += 1;
        for i in 0..MIN_GENERATED {
            let mut rng = Rng::new(CaseContext::seed_for("intersect.curve_class_p1", i));
            let Some(v) = Runner.generate(&mut rng) else { continue };
            let s: Script = serde_json::from_value(v).unwrap();
            let mut pool = build_pool(&s.objects).unwrap();
            for x in &s.ops {
                match x {
                    OpIn::XsectCurve { c, tol, srf, uv, prm, p, .. } => {
                        let mut curve = pool.take_curve(c.unwrap()).unwrap();
                        let surfaces: Vec<&Surface> =
                            srf.iter().map(|x| pool.surface_at(*x).unwrap().unwrap()).collect();
                        let uvs: Vec<Point2> = uv.iter().map(|q| uvp(*q)).collect();
                        let r = cc_mod::set_xsect_curve_through_point(
                            &k, &mut curve, zone_tol3d(&k, *tol), &mut [], &surfaces, &uvs, *prm, v3(*p),
                        );
                        bump(match r {
                            Ok(r) => format!(
                                "xsect success={} modified={} dev={:?}",
                                r.success,
                                r.modified_curve,
                                r.deviation.map(|d| d == 0.0)
                            ),
                            Err(e) => format!("xsect err {e}"),
                        });
                    }
                    OpIn::Apply { .. } => bump("apply".into()),
                    OpIn::Cull { sols, .. } => bump(format!("cull n={}", sols.len().min(1))),
                    OpIn::Angle { .. } => bump("angle".into()),
                    OpIn::TolPair { .. } => bump("tol_pair".into()),
                    OpIn::TouchWinding { .. } | OpIn::TouchConnected { .. } => bump("touch".into()),
                    OpIn::SetPcParams { .. } => bump("set_pc_params".into()),
                    OpIn::SqueezeEnd { .. } => bump("squeeze".into()),
                    _ => {}
                }
            }
        }
        for (k, v) in stats {
            println!("{v:6} {k}");
        }
    }

    /// Prints generated case `CC_CASE` as JSON (a debugging aid:
    /// `CC_CASE=6 cargo test -p goldens --lib dump_case -- --ignored --nocapture`).
    #[test]
    #[ignore = "debugging aid; needs CC_CASE"]
    fn dump_case() {
        let i: usize = std::env::var("CC_CASE").unwrap().parse().unwrap();
        let mut rng = Rng::new(CaseContext::seed_for("intersect.curve_class_p1", i));
        let v = Runner.generate(&mut rng).unwrap();
        println!("{}", serde_json::to_string(&v).unwrap());
    }
}


#[cfg(test)]
mod bounded_drop_tests {
    use super::*;

    /// These are the classification rows whose target omissions were certified
    /// individually; their certified answers are kept in `certified/` (not results to
    /// re-bless: answers proved right). They pass through the caller's production check
    /// of the returned bound, without a test hook or captured solver inputs.
    #[test]
    fn target_bounded_classification_rows_keep_their_certified_answers() {
        let golden = crate::golden::read(&crate::golden::certified_dir(), Runner.id()).unwrap();
        let cases = Runner.cases(&CaseContext { root: crate::case::repo_root(), seeds: 16 }).unwrap();
        let names = [
            "gen0029", "gen0330", "gen0463", "gen0515", "gen0562",
            "gen0619", "gen0924", "gen1147", "gen1312", "gen1510",
            "gen1724", "gen1733", "gen1737", "gen1874", "gen1947",
        ];
        let mut checked = 0;
        for name in names {
            let matching: Vec<_> = cases.iter().filter(|case| case.name == name).collect();
            assert_eq!(matching.len(), 1, "{name}: expected exactly one live case");
            let output = Runner.run_rust(matching[0]).unwrap();
            let now = crate::golden::encode(name, &output);
            let expected = golden.get(name).unwrap();
            assert!(crate::golden::diff(expected, &now, Runner.abs_floors()).is_none(), "{name}: {now}");
            checked += 1;
        }
        assert_eq!(checked, names.len());
    }
}
