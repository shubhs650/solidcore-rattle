// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `query.edge`. Ported from upstream `SmEdge`'s queries; checked against
//! its golden. Rust: `solidcore::query::edge`.
//!
//! Each case builds a B-rep with the Rust kernel ([`own_scene`]): read from an upstream
//! `.smb` test file (all B-spline geometry, as unit `topology.edgeuse_p1`), a face from a
//! B-spline surface (`CreateFaceFromSurface`) or a wire edge from a curve of any kind the
//! edge code branches on (`CreateWireEdgeFromCurve` over an `SmBSplineCurve`,
//! `SmHermiteCurve`, `SmLine`, `SmEllipse` or `SmCircle`), in upstream's traversal order
//! ([`crate::own_builder`]), then optionally edits one edge with the ported setters
//! (tolerance, start / end vertex point, curve removed). The ported function then runs on
//! that B-rep.
//!
//! Selectors are taken modulo the entity count (the radial ops' edge uses modulo the
//! loop edge uses), so generated cases need no counts. The closest point is the edge
//! curve's point at the normalised edge parameter `nt` plus `offset` (the offset alone
//! without curve); the curve classified by `radial_curve` is the line from the edge's
//! point at `nt` along `dir` over `[0, len]`.
//!
//! Outputs: `failed` (`0` success, `1` a failing status, `-2` where upstream would
//! dereference null; the port returns `InvalidInput`), then
//! on success the op's values. The radial classifications are deferred
//! (`SmEdgeuse::EvaluateBinormal`, unit `topology.edgeuse_p3`, under `EvaluateBinormalStepOff`).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::curve::curve::p2::Curve;
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::{BoundedLineOptions, Line};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::nurbs::math::NOW;
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::query::edge as qe;
use solidcore::topology::edgeuse::p1 as eu1;
use solidcore::topology::{Brep, EdgeId, EdgeuseId};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `query.edge` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// "Upstream would dereference null" (output of the shim, `InvalidInput` in Rust).
const NULL_DEREF: i64 = -2;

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
struct EllipseIn {
    c: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    domain: [f64; 2],
    radii: [f64; 2],
    inside_out: bool,
}

impl ::serde::Serialize for EllipseIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EllipseIn", 6)?;
        __state.serialize_field("c", &self.c)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("radii", &self.radii)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EllipseIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["c", "x", "y", "domain", "radii", "inside_out"];
        let mut c = None;
        let mut x = None;
        let mut y = None;
        let mut domain = None;
        let mut radii = None;
        let mut inside_out = None;
        for __entry in ::serde::de::fields(__content, "struct EllipseIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "c" => ::serde::de::set(&mut c, "c", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "radii" => ::serde::de::set(&mut radii, "radii", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                _ => {}
            }
        }
        Ok(EllipseIn {
            c: ::serde::de::required(c, "c")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            domain: ::serde::de::required(domain, "domain")?,
            radii: ::serde::de::required(radii, "radii")?,
            inside_out: inside_out.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["c", "x", "y", "domain", "radii", "inside_out"]))
    }
}

#[derive(Debug, Clone)]
struct CircleIn {
    c: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    domain: [f64; 2],
    radius: f64,
    inside_out: bool,
}

impl ::serde::Serialize for CircleIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CircleIn", 6)?;
        __state.serialize_field("c", &self.c)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CircleIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["c", "x", "y", "domain", "radius", "inside_out"];
        let mut c = None;
        let mut x = None;
        let mut y = None;
        let mut domain = None;
        let mut radius = None;
        let mut inside_out = None;
        for __entry in ::serde::de::fields(__content, "struct CircleIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "c" => ::serde::de::set(&mut c, "c", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                _ => {}
            }
        }
        Ok(CircleIn {
            c: ::serde::de::required(c, "c")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            domain: ::serde::de::required(domain, "domain")?,
            radius: ::serde::de::required(radius, "radius")?,
            inside_out: inside_out.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["c", "x", "y", "domain", "radius", "inside_out"]))
    }
}

#[derive(Debug, Clone)]
enum CurveIn {
    Bspline(BSplineIn),
    Hermite(HermiteIn),
    Line(LineIn),
    Ellipse(EllipseIn),
    Circle(CircleIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Bspline(__field0) => __serializer.serialize_newtype_variant("CurveIn", 0, "bspline", __field0),
            CurveIn::Hermite(__field0) => __serializer.serialize_newtype_variant("CurveIn", 1, "hermite", __field0),
            CurveIn::Line(__field0) => __serializer.serialize_newtype_variant("CurveIn", 2, "line", __field0),
            CurveIn::Ellipse(__field0) => __serializer.serialize_newtype_variant("CurveIn", 3, "ellipse", __field0),
            CurveIn::Circle(__field0) => __serializer.serialize_newtype_variant("CurveIn", 4, "circle", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "hermite", "line", "ellipse", "circle"];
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
            "ellipse" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Ellipse(::serde::Deserialize::from_content(__content)?))
            }
            "circle" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Circle(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A B-spline surface.
#[derive(Debug, Clone)]
struct BssIn {
    oob: bool,
    net: Vec<Vec<[f64; 4]>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl ::serde::Serialize for BssIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BssIn", 6)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BssIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["oob", "net", "p", "q", "u", "v"];
        let mut oob = None;
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct BssIn", __FIELDS)? {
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
        Ok(BssIn {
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
enum BrepIn {
    /// An upstream test file, relative to `upstream/TestFiles/pt_TestFiles`.
    File {
        file: String,
        rebuild: bool,
    },
    Face {
        surface: BssIn,
        dom: [f64; 4],
    },
    Wire {
        curve: CurveIn,
        t0: f64,
        t1: f64,
    },
}

impl ::serde::Serialize for BrepIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            BrepIn::File { file, rebuild } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("BrepIn", 3)?;
                __state.serialize_field("kind", &"file")?;
                __state.serialize_field("file", file)?;
                __state.serialize_field("rebuild", rebuild)?;
                __state.end()
            }
            BrepIn::Face { surface, dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("BrepIn", 3)?;
                __state.serialize_field("kind", &"face")?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            BrepIn::Wire { curve, t0, t1 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("BrepIn", 4)?;
                __state.serialize_field("kind", &"wire")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("t0", t0)?;
                __state.serialize_field("t1", t1)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for BrepIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["file", "face", "wire"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum BrepIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "file" => {
                const __FIELDS: &[&str] = &["file", "rebuild"];
                let mut file = None;
                let mut rebuild = None;
                for __entry in ::serde::de::fields(__content, "struct variant BrepIn::File", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "file" => ::serde::de::set(&mut file, "file", __value)?,
                        "rebuild" => ::serde::de::set(&mut rebuild, "rebuild", __value)?,
                        _ => {}
                    }
                }
                Ok(BrepIn::File {
                    file: ::serde::de::required(file, "file")?,
                    rebuild: rebuild.unwrap_or_default(),
                })
            }
            "face" => {
                const __FIELDS: &[&str] = &["surface", "dom"];
                let mut surface = None;
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant BrepIn::Face", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(BrepIn::Face {
                    surface: ::serde::de::required(surface, "surface")?,
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "wire" => {
                const __FIELDS: &[&str] = &["curve", "t0", "t1"];
                let mut curve = None;
                let mut t0 = None;
                let mut t1 = None;
                for __entry in ::serde::de::fields(__content, "struct variant BrepIn::Wire", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "t0" => ::serde::de::set(&mut t0, "t0", __value)?,
                        "t1" => ::serde::de::set(&mut t1, "t1", __value)?,
                        _ => {}
                    }
                }
                Ok(BrepIn::Wire {
                    curve: ::serde::de::required(curve, "curve")?,
                    t0: ::serde::de::required(t0, "t0")?,
                    t1: ::serde::de::required(t1, "t1")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// One edge's edits (`edge` a selector).
#[derive(Debug, Clone)]
struct EditsIn {
    edge: i64,
    tol: f64,
    p0: Option<[f64; 3]>,
    p1: Option<[f64; 3]>,
    drop: bool,
}

impl ::serde::Serialize for EditsIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EditsIn", 5)?;
        __state.serialize_field("edge", &self.edge)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("p0", &self.p0)?;
        __state.serialize_field("p1", &self.p1)?;
        __state.serialize_field("drop", &self.drop)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EditsIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["edge", "tol", "p0", "p1", "drop"];
        let mut edge = None;
        let mut tol = None;
        let mut p0 = None;
        let mut p1 = None;
        let mut drop = None;
        for __entry in ::serde::de::fields(__content, "struct EditsIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "p0" => ::serde::de::set(&mut p0, "p0", __value)?,
                "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                "drop" => ::serde::de::set(&mut drop, "drop", __value)?,
                _ => {}
            }
        }
        Ok(EditsIn {
            edge: ::serde::de::required(edge, "edge")?,
            tol: tol.unwrap_or_else(minus_one),
            p0: p0.unwrap_or_default(),
            p1: p1.unwrap_or_default(),
            drop: drop.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["edge", "tol", "p0", "p1", "drop"]))
    }
}

fn minus_one() -> f64 {
    -1.0
}

#[derive(Debug, Clone)]
enum OpIn {
    Bbox {
        edge: i64,
        normal: bool,
        pseudo: bool,
        polar: bool,
        tight: bool,
    },
    Tight {
        edge: i64,
    },
    Closest {
        edge: i64,
        nt: f64,
        offset: [f64; 3],
    },
    Radial {
        eu: i64,
        classify: i64,
        nparam: f64,
    },
    RadialCurve {
        eu: i64,
        nt: f64,
        dir: [f64; 3],
        len: f64,
        orient: u8,
        force: bool,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::Bbox { edge, normal, pseudo, polar, tight } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"bbox")?;
                __state.serialize_field("edge", edge)?;
                __state.serialize_field("normal", normal)?;
                __state.serialize_field("pseudo", pseudo)?;
                __state.serialize_field("polar", polar)?;
                __state.serialize_field("tight", tight)?;
                __state.end()
            }
            OpIn::Tight { edge } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"tight")?;
                __state.serialize_field("edge", edge)?;
                __state.end()
            }
            OpIn::Closest { edge, nt, offset } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"closest")?;
                __state.serialize_field("edge", edge)?;
                __state.serialize_field("nt", nt)?;
                __state.serialize_field("offset", offset)?;
                __state.end()
            }
            OpIn::Radial { eu, classify, nparam } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"radial")?;
                __state.serialize_field("eu", eu)?;
                __state.serialize_field("classify", classify)?;
                __state.serialize_field("nparam", nparam)?;
                __state.end()
            }
            OpIn::RadialCurve { eu, nt, dir, len, orient, force } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"radial_curve")?;
                __state.serialize_field("eu", eu)?;
                __state.serialize_field("nt", nt)?;
                __state.serialize_field("dir", dir)?;
                __state.serialize_field("len", len)?;
                __state.serialize_field("orient", orient)?;
                __state.serialize_field("force", force)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bbox", "tight", "closest", "radial", "radial_curve"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "bbox" => {
                const __FIELDS: &[&str] = &["edge", "normal", "pseudo", "polar", "tight"];
                let mut edge = None;
                let mut normal = None;
                let mut pseudo = None;
                let mut polar = None;
                let mut tight = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Bbox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                        "pseudo" => ::serde::de::set(&mut pseudo, "pseudo", __value)?,
                        "polar" => ::serde::de::set(&mut polar, "polar", __value)?,
                        "tight" => ::serde::de::set(&mut tight, "tight", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Bbox {
                    edge: ::serde::de::required(edge, "edge")?,
                    normal: ::serde::de::required(normal, "normal")?,
                    pseudo: ::serde::de::required(pseudo, "pseudo")?,
                    polar: ::serde::de::required(polar, "polar")?,
                    tight: ::serde::de::required(tight, "tight")?,
                })
            }
            "tight" => {
                const __FIELDS: &[&str] = &["edge"];
                let mut edge = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Tight", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Tight {
                    edge: ::serde::de::required(edge, "edge")?,
                })
            }
            "closest" => {
                const __FIELDS: &[&str] = &["edge", "nt", "offset"];
                let mut edge = None;
                let mut nt = None;
                let mut offset = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Closest", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        "nt" => ::serde::de::set(&mut nt, "nt", __value)?,
                        "offset" => ::serde::de::set(&mut offset, "offset", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Closest {
                    edge: ::serde::de::required(edge, "edge")?,
                    nt: ::serde::de::required(nt, "nt")?,
                    offset: ::serde::de::required(offset, "offset")?,
                })
            }
            "radial" => {
                const __FIELDS: &[&str] = &["eu", "classify", "nparam"];
                let mut eu = None;
                let mut classify = None;
                let mut nparam = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Radial", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "eu" => ::serde::de::set(&mut eu, "eu", __value)?,
                        "classify" => ::serde::de::set(&mut classify, "classify", __value)?,
                        "nparam" => ::serde::de::set(&mut nparam, "nparam", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Radial {
                    eu: ::serde::de::required(eu, "eu")?,
                    classify: ::serde::de::required(classify, "classify")?,
                    nparam: ::serde::de::required(nparam, "nparam")?,
                })
            }
            "radial_curve" => {
                const __FIELDS: &[&str] = &["eu", "nt", "dir", "len", "orient", "force"];
                let mut eu = None;
                let mut nt = None;
                let mut dir = None;
                let mut len = None;
                let mut orient = None;
                let mut force = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::RadialCurve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "eu" => ::serde::de::set(&mut eu, "eu", __value)?,
                        "nt" => ::serde::de::set(&mut nt, "nt", __value)?,
                        "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                        "len" => ::serde::de::set(&mut len, "len", __value)?,
                        "orient" => ::serde::de::set(&mut orient, "orient", __value)?,
                        "force" => ::serde::de::set(&mut force, "force", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::RadialCurve {
                    eu: ::serde::de::required(eu, "eu")?,
                    nt: ::serde::de::required(nt, "nt")?,
                    dir: ::serde::de::required(dir, "dir")?,
                    len: ::serde::de::required(len, "len")?,
                    orient: ::serde::de::required(orient, "orient")?,
                    force: ::serde::de::required(force, "force")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    brep: BrepIn,
    edits: Option<EditsIn>,
    op: OpIn,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeMap as _;
        let mut __state = __serializer.serialize_map(None)?;
        __state.serialize_entry(&"brep", &self.brep)?;
        __state.serialize_entry(&"edits", &self.edits)?;
        {
            ::serde::Serialize::serialize(&self.op, ::serde::__private::FlatSerializer(&mut __state))?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "edits"];
        let mut brep = None;
        let mut edits = None;
        let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "edits" => ::serde::de::set(&mut edits, "edits", __value)?,
                _ => __rest.push((__key, __value.held())),
            }
        }
        let op = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
        Ok(Inputs {
            brep: ::serde::de::required(brep, "brep")?,
            edits: edits.unwrap_or_default(),
            op,
        })
    }
}

// ---- encoding ---------------------------------------------------------------------

/// The `.smb` path of a B-rep input ("" when it is not a file).
fn path_of(br: &BrepIn) -> Result<String, HarnessError> {
    match br {
        BrepIn::File { file, .. } => {
            let p = crate::fixtures::upstream_test_file(&crate::case::repo_root(), file)?;
            Ok(p.to_string_lossy().into_owned())
        }
        _ => Ok(String::new()),
    }
}

/// Resolves a selector modulo `n` (`None` when there is nothing to select).
fn sel(s: i64, n: usize) -> Option<usize> {
    if n == 0 {
        return None;
    }
    Some(s.rem_euclid(n as i64) as usize)
}

// ---- the B-rep, as both sides see it ----------------------------------------------

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn build_curve(k: &Kernel, c: &CurveIn) -> Result<Curve, HarnessError> {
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
        CurveIn::Ellipse(e) => {
            let opts = EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: e.inside_out,
            };
            Ok(Curve::from(
                Ellipse::new(
                    k,
                    v3(e.c),
                    v3(e.x),
                    v3(e.y),
                    Extent1d::from_min_max(e.domain[0], e.domain[1]),
                    e.radii[0],
                    e.radii[1],
                    &opts,
                )
                .map_err(|e| harness(format!("ellipse: {e}")))?,
            ))
        }
        CurveIn::Circle(e) => {
            let opts = EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: e.inside_out,
            };
            Ok(Curve::from(
                Ellipse::new_circle(
                    k,
                    v3(e.c),
                    v3(e.x),
                    v3(e.y),
                    Extent1d::from_min_max(e.domain[0], e.domain[1]),
                    e.radius,
                    &opts,
                )
                .map_err(|e| harness(format!("circle: {e}")))?,
            ))
        }
    }
}

/// The case's B-rep, built by the Rust kernel ([`own_scene`]).
struct Scene {
    brep: Brep,
    /// Loop edge uses, in id order.
    loop_eus: Vec<EdgeuseId>,
}

/// The `query.edge` shim's conventions: its own `walk` registers no edge list ahead of
/// the traversal; no `init_gaps` walk; geometry owned under the arena identities (the
/// `topology.edgeuse_p1` import's naming).
const CONVENTIONS: crate::own_builder::Conventions<'static> = crate::own_builder::Conventions {
    skip_edge_list: true,
    ..crate::own_builder::Conventions::EDGEUSE_GRAPH
};

/// The Rust side's scene: the shim's `build` made by the Rust kernel (the `.smb` reader,
/// `CreateFaceFromSurface` or `CreateWireEdgeFromCurve` on the case's curve), renumbered
/// into the shim's traversal order, then the shim's `edit` applied by the ported setters.
fn own_scene(k: &mut Kernel, i: &Inputs) -> Result<Result<Scene, Output>, HarnessError> {
    use crate::own_builder::{build_with, failed_output, finish, in_new_brep, read_as, Built};
    use crate::units::topology_edgeuse_p1 as eu;
    let path = path_of(&i.brep)?;
    let built = match &i.brep {
        BrepIn::File { rebuild, .. } => read_as(k, &path, *rebuild, false, false, &CONVENTIONS)?,
        BrepIn::Face { surface, dom } => {
            // the face block always writes form 0 (`push_surface`)
            let src = eu::BrepIn::Face {
                surface: eu::SrfIn::Bspline(eu::BssIn {
                    oob: surface.oob,
                    form: 0,
                    net: surface.net.clone(),
                    p: surface.p,
                    q: surface.q,
                    u: surface.u.clone(),
                    v: surface.v.clone(),
                }),
                dom: *dom,
            };
            build_with(k, &src, false, false, &CONVENTIONS)?
                .ok_or_else(|| harness("face source not built"))?
        }
        BrepIn::Wire { curve, t0, t1 } => {
            let c = build_curve(k, curve)?;
            let ivl = Extent1d::from_min_max(*t0, *t1);
            let raw = in_new_brep(k, |k, b| {
                solidcore::topology::brep::p5::create_wire_edge_from_curve(k, b, c, ivl)
                    .map(|_| ())
            })?;
            finish(k, raw, false, false, &CONVENTIONS)?
        }
    };
    let mut brep = match built {
        Built::Brep(b) => *b,
        Built::Failed(e) => return Ok(Err(failed_output(&e))),
    };
    if let Err(e) = edit(k, &mut brep, i.edits.as_ref()) {
        return Ok(Err(rust_err(&e)));
    }
    let loop_eus = brep
        .edgeuses()
        .ids()
        .filter(|&eu| eu1::is_loop_edgeuse(&brep, eu).unwrap_or(false))
        .collect();
    Ok(Ok(Scene {
        brep,
        loop_eus,
    }))
}

/// The shim's `edit` on the Rust B-rep: on edge `edge` (modulo the edge count),
/// `SetTolerance(tol, FALSE, FALSE)` when `tol >= 0`, `SetPoint` of the start / end
/// vertex (`GetVertices`), `SetCurve(NULL, TRUE, FALSE, FALSE)` when `drop`.
fn edit(k: &mut Kernel, b: &mut Brep, e: Option<&EditsIn>) -> Result<(), SolidError> {
    use solidcore::topology::brep::p2::ArenaNotifyState;
    use solidcore::topology::edge as ed;
    let Some(e) = e else {
        return Ok(());
    };
    let Some(idx) = sel(e.edge, b.edges().len()) else {
        return Ok(());
    };
    let id = EdgeId::from_index(u32::try_from(idx).unwrap_or(u32::MAX));
    if e.tol >= 0.0 {
        ed::set_tolerance(b, id, e.tol, false, false)?;
    }
    if e.p0.is_some() || e.p1.is_some() {
        let (start, end) = ed::start_end_vertices(b, id)?;
        for (v, p) in [(start, e.p0), (end, e.p1)] {
            let (Some(v), Some(p)) = (v, p) else {
                continue;
            };
            let mut state = ArenaNotifyState::new(b);
            let env = state.env(None);
            let key_of = env.key_of;
            solidcore::topology::vertex::set_point(
                b,
                v,
                v3(p),
                env.records,
                env.attributes,
                Some(&mut k.context),
                key_of(solidcore::EntityRef::Vertex(v)),
                &|vu| key_of(solidcore::EntityRef::Vertexuse(vu)),
            )?;
        }
    }
    if e.drop {
        let mut state = ArenaNotifyState::new(b);
        let mut env = state.env(None);
        ed::set_curve(
            b,
            id,
            None,
            ed::SetCurveOptions {
                delete_old_curve: true,
                dbg_warn_leaks: false,
                call_notify: false,
            },
            &mut env,
            [None, None],
        )?;
    }
    Ok(())
}

/// An op with its selectors resolved and derived inputs computed.
#[derive(Debug, Clone)]
enum Resolved {
    Bbox {
        edge: usize,
        req: BoundingBoxRequest,
        tight: bool,
    },
    Tight {
        edge: usize,
    },
    Closest {
        edge: usize,
        point: Vec3,
    },
    Radial {
        eu: usize,
        classify: usize,
        nparam: f64,
    },
    RadialCurve {
        eu: usize,
        t: f64,
        line: LineIn,
        orient: u8,
        force: bool,
    },
}

/// The edge curve's point at normalised edge parameter `nt` (`None` without curve or
/// when it cannot be evaluated) and the parameter.
fn edge_point(k: &Kernel, br: &Brep, e: EdgeId, nt: f64) -> Option<(f64, Vec3)> {
    let edge = br.edge(e).ok()?;
    let t = edge.interval.evaluate(nt);
    let p = edge.curve.as_ref()?.evaluate_point(k, t).ok()?;
    Some((t, p))
}

fn resolve(k: &Kernel, s: &Scene, op: &OpIn) -> Option<Resolved> {
    let n_e = s.brep.edges().len();
    let n_l = s.loop_eus.len();
    let eid = |i: usize| EdgeId::from_index(i as u32);
    Some(match *op {
        OpIn::Bbox {
            edge,
            normal,
            pseudo,
            polar,
            tight,
        } => Resolved::Bbox {
            edge: sel(edge, n_e)?,
            req: BoundingBoxRequest {
                normal,
                pseudo,
                polar,
            },
            tight,
        },
        OpIn::Tight { edge } => Resolved::Tight {
            edge: sel(edge, n_e)?,
        },
        OpIn::Closest { edge, nt, offset } => {
            let e = sel(edge, n_e)?;
            let base = edge_point(k, &s.brep, eid(e), nt).map_or(Vec3::ZERO, |(_, p)| p);
            Resolved::Closest {
                edge: e,
                point: base + v3(offset),
            }
        }
        OpIn::Radial {
            eu,
            classify,
            nparam,
        } => Resolved::Radial {
            eu: s.loop_eus.get(sel(eu, n_l)?)?.index() as usize,
            classify: s.loop_eus.get(sel(classify, n_l)?)?.index() as usize,
            nparam,
        },
        OpIn::RadialCurve {
            eu,
            nt,
            dir,
            len,
            orient,
            force,
        } => {
            let id = *s.loop_eus.get(sel(eu, n_l)?)?;
            let e = s.brep.edgeuse(id).ok()?.edge?;
            let (t, p) = edge_point(k, &s.brep, e, nt)?;
            Resolved::RadialCurve {
                eu: id.index() as usize,
                t,
                line: LineIn {
                    p: [p.x, p.y, p.z],
                    v: dir,
                    domain: [0.0, len],
                    scale: 1.0,
                    inside_out: false,
                },
                orient,
                force,
            }
        }
    })
}

fn no_entity() -> Output {
    Output::err("no_entity_of_that_kind")
}

// ---- Rust side --------------------------------------------------------------------

fn box_values(e: &Extent3d) -> Vec<f64> {
    (0..3)
        .map(|i| e.min_at(i))
        .chain((0..3).map(|i| e.max_at(i)))
        .collect()
}

fn boxes_output(o: Output, bx: &BoundingBoxes) -> Output {
    let mut o = o;
    if let Some(nb) = &bx.normal {
        o = o.values("normal", box_values(nb));
    }
    if let Some(pb) = &bx.pseudo {
        let mut v = Vec::new();
        for w in pb.basis() {
            v.extend([w.x, w.y, w.z]);
        }
        for iv in pb.intervals() {
            v.extend([iv.min(), iv.max()]);
        }
        o = o.values("pseudo", v);
    }
    if let Some(pl) = &bx.polar {
        let mut v = vec![f64::from(pl.state().code())];
        for w in pl.basis() {
            v.extend([w.x, w.y, w.z]);
        }
        let d = pl.domain();
        v.extend([d.u_min(), d.v_min(), d.u_max(), d.v_max()]);
        o = o.values("polar", v);
    }
    o
}

/// A Rust error as an output: deferred, `-2` for `InvalidInput`, else failed.
fn rust_err(e: &SolidError) -> Output {
    if let Some(o) = Output::unported(e) {
        return o;
    }
    let failed = if matches!(e, SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }) {
        NULL_DEREF
    } else {
        1
    };
    Output::new().int("failed", failed)
}

fn orient_of(code: u8) -> OrientType {
    match code {
        1 => OrientType::Same,
        2 => OrientType::Opposite,
        _ => OrientType::Unknown,
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut k = Kernel::default();
    let mut s = match own_scene(&mut k, i)? {
        Ok(s) => s,
        Err(o) => return Ok(o),
    };
    let Some(r) = resolve(&k, &s, &i.op) else {
        return Ok(no_entity());
    };
    let br = &mut s.brep;
    let eid = |i: usize| EdgeId::from_index(i as u32);
    let euid = |i: usize| EdgeuseId::from_index(i as u32);
    let ok = Output::new().int("failed", 0);
    Ok(match r {
        Resolved::Bbox { edge, req, tight } => {
            match qe::calculate_bounding_box(&k, br, eid(edge), req, tight) {
                Ok(bx) => boxes_output(ok, &bx),
                Err(e) => rust_err(&e),
            }
        }
        Resolved::Tight { edge } => match qe::calculate_tight_bounding_box(&k, br, eid(edge)) {
            Ok(bb) => ok.values("box", box_values(&bb.unwrap_or_else(Extent3d::new))),
            Err(e) => rust_err(&e),
        },
        Resolved::Closest { edge, point } => match qe::closest_point(&k, br, eid(edge), point) {
            Ok(Some(cp)) => ok
                .int("found", 1)
                .values("closest", vec![cp.parameter, cp.distance]),
            Ok(None) => ok.int("found", 0),
            Err(e) => rust_err(&e),
        },
        Resolved::Radial {
            eu,
            classify,
            nparam,
        } => {
            let Some(edge) = br.edgeuse(euid(eu)).ok().and_then(|x| x.edge) else {
                return Ok(Output::new().int("failed", NULL_DEREF));
            };
            match qe::radial_sector_classify(&k, br, edge, nparam, euid(eu), euid(classify)) {
                Ok(c) => ok.int("result", i64::from(c.code())),
                Err(e) => rust_err(&e),
            }
        }
        Resolved::RadialCurve {
            eu,
            t,
            line,
            orient,
            force,
        } => {
            let Some(edge) = br.edgeuse(euid(eu)).ok().and_then(|x| x.edge) else {
                return Ok(Output::new().int("failed", NULL_DEREF));
            };
            let ivl = Extent1d::from_min_max(line.domain[0], line.domain[1]);
            let c = build_curve(&k, &CurveIn::Line(line))?;
            match qe::radial_sector_of_curve_classify(
                &k,
                br,
                edge,
                euid(eu),
                t,
                &c,
                &ivl,
                orient_of(orient),
                force,
            ) {
                Ok(c) => ok.int("result", i64::from(c.code())),
                Err(e) => rust_err(&e),
            }
        }
    })
}

// ---- generation -------------------------------------------------------------------

/// The upstream `.smb` files used (all B-spline geometry, as unit
/// `topology.edgeuse_p1`).
const FILES: [&str; 15] = [
    "Mouse.smb",
    "Endcap.smb",
    "box_with_large_fillet.smb",
    "cone.smb",
    "disk.smb",
    "ellips_ts2.smb",
    "plane_circ.smb",
    "plane_square.smb",
    "sphere.smb",
    "surf_extrude.smb",
    "surf_rev.smb",
    "surf_sphere150.smb",
    "torus.smb",
    "toruswvy.smb",
    "vase_rev.smb",
];

fn clamped_knots(rng: &mut Rng, p: usize, n: usize, a: f64, b: f64) -> Vec<f64> {
    let inner = n - p;
    let mut ks: Vec<f64> = (0..inner)
        .map(|_| a + (b - a) * rng.uniform(0.05, 0.95))
        .collect();
    ks.sort_by(f64::total_cmp);
    let mut u = vec![a; p + 1];
    u.extend(ks);
    u.extend(vec![b; p + 1]);
    u
}

fn scale_pick(rng: &mut Rng) -> f64 {
    *rng.choose(&[1e-4, 1e-2, 1.0, 1.0, 1.0, 1.0, 1e2, 1e5])
        .unwrap_or(&1.0)
}

fn unit_dir(rng: &mut Rng) -> [f64; 3] {
    let mut d = rng.point3(-1.0, 1.0);
    if d.iter().all(|c| c.abs() < 0.1) {
        d = [1.0, 0.0, 0.0];
    }
    d
}

/// A wire curve and its edge interval.
fn gen_wire(rng: &mut Rng) -> BrepIn {
    let scale = scale_pick(rng);
    let o = rng.point3(-2.0, 2.0).map(|c| c * scale);
    let (curve, a, b) = match rng.below(6) {
        0 | 1 => {
            let p = 1 + rng.below(3) as usize;
            let n = p + rng.below(4) as usize;
            let rational = rng.chance(0.25);
            let straight = rng.chance(0.2);
            let dir = unit_dir(rng);
            let cpts = (0..=n)
                .map(|i| {
                    let w = if rational { rng.uniform(0.5, 2.0) } else { NOW };
                    let k = if rational { w } else { 1.0 };
                    let base = if straight {
                        dir.map(|d| d * i as f64)
                    } else {
                        [
                            i as f64 + rng.uniform(-0.3, 0.3),
                            rng.uniform(-1.0, 1.0),
                            rng.uniform(-1.0, 1.0),
                        ]
                    };
                    [
                        (o[0] + base[0] * scale) * k,
                        (o[1] + base[1] * scale) * k,
                        (o[2] + base[2] * scale) * k,
                        w,
                    ]
                })
                .collect();
            let (a, b) = if rng.chance(0.5) {
                (0.0, 1.0)
            } else {
                (rng.uniform(-5.0, 0.0), rng.uniform(1.0, 6.0))
            };
            (
                CurveIn::Bspline(BSplineIn {
                    dim: 3,
                    oob: rng.chance(0.2),
                    cpts,
                    p,
                    u: clamped_knots(rng, p, n, a, b),
                }),
                a,
                b,
            )
        }
        2 => (
            CurveIn::Line(LineIn {
                p: o,
                v: unit_dir(rng).map(|c| c * scale),
                domain: [rng.uniform(-2.0, 0.0), rng.uniform(0.5, 3.0)],
                scale: if rng.chance(0.3) {
                    rng.uniform(0.5, 3.0)
                } else {
                    1.0
                },
                inside_out: rng.chance(0.2),
            }),
            -10.0,
            10.0,
        ),
        3 => {
            let d0 = rng.uniform(-90.0, 90.0);
            let d1 = d0 + rng.uniform(10.0, 360.0);
            (
                CurveIn::Circle(CircleIn {
                    c: o,
                    x: unit_dir(rng),
                    y: unit_dir(rng),
                    domain: [d0, d1],
                    radius: scale * rng.uniform(0.2, 3.0),
                    inside_out: rng.chance(0.2),
                }),
                0.0,
                1.0,
            )
        }
        4 => {
            let d0 = rng.uniform(-90.0, 90.0);
            let d1 = d0 + rng.uniform(10.0, 360.0);
            (
                CurveIn::Ellipse(EllipseIn {
                    c: o,
                    x: unit_dir(rng),
                    y: unit_dir(rng),
                    domain: [d0, d1],
                    radii: [scale * rng.uniform(0.2, 3.0), scale * rng.uniform(0.2, 3.0)],
                    inside_out: rng.chance(0.2),
                }),
                0.0,
                1.0,
            )
        }
        _ => (
            CurveIn::Hermite(HermiteIn {
                dim: 3,
                p1: o,
                d1: rng.point3(-3.0, 3.0).map(|c| c * scale),
                p2: rng.point3(-2.0, 2.0).map(|c| c * scale),
                d2: rng.point3(-3.0, 3.0).map(|c| c * scale),
            }),
            0.0,
            1.0,
        ),
    };
    let (t0, t1) = match &curve {
        CurveIn::Line(l) => (l.domain[0], l.domain[1]),
        _ if rng.chance(0.4) => (a, b),
        _ => (
            a + (b - a) * rng.uniform(0.0, 0.4),
            b - (b - a) * rng.uniform(0.0, 0.4),
        ),
    };
    BrepIn::Wire { curve, t0, t1 }
}

fn gen_face(rng: &mut Rng) -> BrepIn {
    let scale = scale_pick(rng);
    let p = 1 + rng.below(3) as usize;
    let q = 1 + rng.below(3) as usize;
    let n = p + rng.below(3) as usize;
    let m = q + rng.below(3) as usize;
    let net = (0..=n)
        .map(|i| {
            (0..=m)
                .map(|j| {
                    [
                        i as f64 * scale,
                        j as f64 * scale,
                        rng.uniform(-0.5, 0.5) * scale,
                        NOW,
                    ]
                })
                .collect()
        })
        .collect();
    let s = BssIn {
        oob: rng.chance(0.2),
        net,
        p,
        q,
        u: clamped_knots(rng, p, n, 0.0, 1.0),
        v: clamped_knots(rng, q, m, 0.0, 1.0),
    };
    let dom = if rng.chance(0.5) {
        [0.0, 0.0, 1.0, 1.0]
    } else {
        [
            rng.uniform(0.0, 0.3),
            rng.uniform(0.0, 0.3),
            rng.uniform(0.7, 1.0),
            rng.uniform(0.7, 1.0),
        ]
    };
    BrepIn::Face { surface: s, dom }
}

fn gen_sel(rng: &mut Rng) -> i64 {
    rng.below(1 << 20) as i64
}

/// A normalised parameter: interior, an end, or just outside.
fn gen_nt(rng: &mut Rng) -> f64 {
    match rng.below(6) {
        0 => 0.0,
        1 => 1.0,
        2 => *rng.choose(&[-1e-9, 1.0 + 1e-9, 1e-12, 0.5]).unwrap_or(&0.5),
        _ => rng.uniform(0.0, 1.0),
    }
}

/// An offset from the curve: on it, at a tolerance, near or far, scaled.
fn gen_offset(rng: &mut Rng) -> [f64; 3] {
    let mag = *rng
        .choose(&[0.0, 1e-12, 1e-7, 1e-3, 0.1, 1.0, 10.0, 1e4])
        .unwrap_or(&1.0);
    rng.point3(-1.0, 1.0).map(|c| c * mag)
}

fn gen_edits(rng: &mut Rng, radial: bool) -> Option<EditsIn> {
    if !rng.chance(0.4) {
        return None;
    }
    let tol = *rng
        .choose(&[-1.0, 0.0, 1e-12, 1e-9, 1e-6, 1e-3, 0.1, 10.0])
        .unwrap_or(&-1.0);
    let mv = |rng: &mut Rng| -> Option<[f64; 3]> {
        rng.chance(0.3).then(|| {
            let mag = *rng.choose(&[0.0, 1e-9, 1e-3, 1.0, 100.0]).unwrap_or(&1.0);
            rng.point3(-1.0, 1.0).map(|c| c * mag)
        })
    };
    Some(EditsIn {
        edge: gen_sel(rng),
        tol,
        p0: mv(rng),
        p1: mv(rng),
        drop: !radial && rng.chance(0.1),
    })
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let brep = match rng.below(10) {
        0..=4 => BrepIn::File {
            file: (*rng.choose(&FILES).unwrap_or(&"cone.smb")).to_string(),
            rebuild: rng.chance(0.2),
        },
        5 | 6 => gen_face(rng),
        _ => gen_wire(rng),
    };
    let has_loops = !matches!(brep, BrepIn::Wire { .. });
    let pick = if has_loops {
        rng.below(10)
    } else {
        rng.below(7)
    };
    let op = match pick {
        0 | 1 => OpIn::Bbox {
            edge: gen_sel(rng),
            normal: rng.chance(0.7),
            pseudo: rng.chance(0.5),
            polar: rng.chance(0.5),
            tight: rng.chance(0.4),
        },
        2 | 3 => OpIn::Tight { edge: gen_sel(rng) },
        4..=6 => OpIn::Closest {
            edge: gen_sel(rng),
            nt: gen_nt(rng),
            offset: gen_offset(rng),
        },
        7 | 8 => OpIn::Radial {
            eu: gen_sel(rng),
            classify: gen_sel(rng),
            nparam: gen_nt(rng),
        },
        _ => OpIn::RadialCurve {
            eu: gen_sel(rng),
            nt: rng.uniform(0.0, 1.0),
            dir: unit_dir(rng),
            len: *rng.choose(&[1e-3, 0.1, 1.0, 10.0]).unwrap_or(&1.0),
            orient: rng.below(3) as u8,
            force: rng.chance(0.5),
        },
    };
    let radial = matches!(op, OpIn::Radial { .. } | OpIn::RadialCurve { .. });
    Inputs {
        brep,
        edits: gen_edits(rng, radial),
        op,
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "query.edge"
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse::<Inputs>()?)
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
    }
}
