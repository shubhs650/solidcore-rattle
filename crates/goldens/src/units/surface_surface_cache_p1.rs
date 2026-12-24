// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.surface_cache_p1`: the surface cache members owned by the unit
//! (bounding planes of a patch, the Bezier approximation and size tolerances of sub-patches,
//! patch corners, the alternate curve caches, the top of the decomposition tree, leaf
//! classification, knot continuity, iso boundary curves, lazily built polar boxes, simple
//! queries) and the file-static helpers of `SmSurfaceCache.cpp`.
//!
//! Ported from upstream `source/SMLib/src/SmSurfaceCache.cpp` (decomposition trees are built
//! by hand); checked against its golden. Rust: `solidcore::surface::surface_cache::p1`. The
//! `push_*` encoders stay for the runners that still feed these inputs to the C++.
//!
//! A case is an optional surface `srf` (`oob`, `form` and an inline or `.sms` surface) and an
//! `op` with its parameters. The Rust side produces a flat record; the runner reports its first entry as the `status` (`0` = `SM_SUCCESS`, else the
//! `SmStatus`; `1007` for a Rust `InvalidInput`, `-1` for a Rust error upstream cannot
//! produce) and the rest as the `out` values.
//!
//! Deferred cases: the paths into unported units (`SmSurface::IsSingularity` in every
//! Bezier approximation, `SmSurface::EvaluateNormal` for collinear boundary samples and the
//! polar boxes of low degree surfaces, `SmSurface::GetFace`). Every run has at least
//! [`MIN_GENERATED`] generated cases; generated inputs outside the C++ reference wrapper's
//! input contract ([`keeps_contract`]) are redrawn.

use serde_json::Value;

use solidcore::curve::curve::p2::CurveKind;
use solidcore::curve::curve::Curve as SmCurve;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::geom_utility::p2::ContinuityType;
use solidcore::geom::polar_box::{PolarBox, PolarBoxState};
use solidcore::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
    TreeOwner,
};
use solidcore::geom::vector2d::{Point2, Vec2};
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::nurbs_srf::allocate_nurb_surface;
use solidcore::nurbs::srf_basic::Surface as NlSurface;
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::surface::surface_cache::p1::{
    self as sc, AltCacheKey, AltSrfCache, AltSrfCacheType, BezierAux2d, BezierPatch,
    PatchBoundaryBoundingPlanes, SurfaceCache, SurfaceCacheOptions,
};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::cases::contract::{self, Limits};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 800;

/// `surface.surface_cache_p1` runner.
pub struct Runner;

pub(crate) fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// The handle of the cache surface in trees (faces are `0..`).
const SURFACE_HANDLE: i64 = -7;

// ---- inputs -----------------------------------------------------------------------

/// An inline surface: control net as stored (`[x, y, z, w]`, rows in u), degrees,
/// knots.
#[derive(Debug, Clone)]
pub(crate) struct InlineSrf {
    pub(crate) net: Vec<Vec<[f64; 4]>>,
    pub(crate) p: usize,
    pub(crate) q: usize,
    pub(crate) u: Vec<f64>,
    pub(crate) v: Vec<f64>,
}

impl ::serde::Serialize for InlineSrf {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineSrf", 5)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineSrf {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["net", "p", "q", "u", "v"];
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct InlineSrf", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                _ => {}
            }
        }
        Ok(InlineSrf {
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["net", "p", "q", "u", "v"]))
    }
}

/// A surface input.
#[derive(Debug, Clone)]
pub(crate) enum SrfIn {
    /// An upstream `.sms` file (absolute path after fixture expansion).
    File { sms: String },
    /// Inline data.
    Inline(InlineSrf),
}

impl ::serde::Serialize for SrfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SrfIn::File { sms } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SrfIn", 1)?;
                __state.serialize_field("sms", sms)?;
                __state.end()
            }
            SrfIn::Inline(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SrfIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<SrfIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["sms"];
            let mut sms = None;
            for __entry in ::serde::de::fields(__content, "struct variant SrfIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "sms" => ::serde::de::set(&mut sms, "sms", __value)?,
                    _ => {}
                }
            }
            Ok(SrfIn::File {
                sms: ::serde::de::required(sms, "sms")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __inline(__content: ::serde::de::Content) -> ::std::result::Result<SrfIn, ::serde::de::ContentError> {
            Ok(SrfIn::Inline(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __inline(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("SrfIn"))
    }
}

/// A B-spline surface with its flags.
#[derive(Debug, Clone)]
pub(crate) struct BssIn {
    pub(crate) oob: bool,
    pub(crate) form: u8,
    pub(crate) srf: SrfIn,
}

impl ::serde::Serialize for BssIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BssIn", 3)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("srf", &self.srf)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BssIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["oob", "form", "srf"];
        let mut oob = None;
        let mut form = None;
        let mut srf = None;
        for __entry in ::serde::de::fields(__content, "struct BssIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                _ => {}
            }
        }
        Ok(BssIn {
            oob: oob.unwrap_or_default(),
            form: form.unwrap_or_else(default_form),
            srf: ::serde::de::required(srf, "srf")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["oob", "form", "srf"]))
    }
}

pub(crate) fn default_form() -> u8 {
    BSplineSurfaceForm::Unspecified as u8
}

/// An inline curve: dimension, control points as stored, degree, knots.
#[derive(Debug, Clone)]
pub(crate) struct CrvIn {
    pub(crate) dim: u64,
    pub(crate) cpts: Vec<[f64; 4]>,
    pub(crate) p: usize,
    pub(crate) u: Vec<f64>,
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CrvIn", 4)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "cpts", "p", "u"];
        let mut dim = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct CrvIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(CrvIn {
            dim: ::serde::de::required(dim, "dim")?,
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "cpts", "p", "u"]))
    }
}

/// Alternate cache user data (`None` = null pointer).
#[derive(Debug, Clone, Default)]
pub(crate) struct KeyIn {
    pub(crate) vec: Option<[f64; 3]>,
    pub(crate) b: Option<bool>,
    pub(crate) l: Option<i64>,
    pub(crate) d: Option<f64>,
    pub(crate) p: Option<i64>,
}

impl ::serde::Serialize for KeyIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("KeyIn", 0 + usize::from(!Option::is_none(&self.vec)) + usize::from(!Option::is_none(&self.b)) + usize::from(!Option::is_none(&self.l)) + usize::from(!Option::is_none(&self.d)) + usize::from(!Option::is_none(&self.p)))?;
        if !Option::is_none(&self.vec) {
            __state.serialize_field("vec", &self.vec)?;
        }
        if !Option::is_none(&self.b) {
            __state.serialize_field("b", &self.b)?;
        }
        if !Option::is_none(&self.l) {
            __state.serialize_field("l", &self.l)?;
        }
        if !Option::is_none(&self.d) {
            __state.serialize_field("d", &self.d)?;
        }
        if !Option::is_none(&self.p) {
            __state.serialize_field("p", &self.p)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for KeyIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["vec", "b", "l", "d", "p"];
        let mut vec = None;
        let mut b = None;
        let mut l = None;
        let mut d = None;
        let mut p = None;
        for __entry in ::serde::de::fields(__content, "struct KeyIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "vec" => ::serde::de::set(&mut vec, "vec", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "l" => ::serde::de::set(&mut l, "l", __value)?,
                "d" => ::serde::de::set(&mut d, "d", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                _ => {}
            }
        }
        Ok(KeyIn {
            vec: vec.unwrap_or_default(),
            b: b.unwrap_or_default(),
            l: l.unwrap_or_default(),
            d: d.unwrap_or_default(),
            p: p.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["vec", "b", "l", "d", "p"]))
    }
}

#[derive(Debug, Clone)]
struct AltIn {
    ty: u8,
    approx: f64,
    angle: f64,
    key: KeyIn,
    c3: Option<Vec<CrvIn>>,
    cuv: Option<Vec<CrvIn>>,
}

impl ::serde::Serialize for AltIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("AltIn", 4 + usize::from(!Option::is_none(&self.c3)) + usize::from(!Option::is_none(&self.cuv)))?;
        __state.serialize_field("ty", &self.ty)?;
        __state.serialize_field("approx", &self.approx)?;
        __state.serialize_field("angle", &self.angle)?;
        __state.serialize_field("key", &self.key)?;
        if !Option::is_none(&self.c3) {
            __state.serialize_field("c3", &self.c3)?;
        }
        if !Option::is_none(&self.cuv) {
            __state.serialize_field("cuv", &self.cuv)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for AltIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ty", "approx", "angle", "key", "c3", "cuv"];
        let mut ty = None;
        let mut approx = None;
        let mut angle = None;
        let mut key = None;
        let mut c3 = None;
        let mut cuv = None;
        for __entry in ::serde::de::fields(__content, "struct AltIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ty" => ::serde::de::set(&mut ty, "ty", __value)?,
                "approx" => ::serde::de::set(&mut approx, "approx", __value)?,
                "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                "key" => ::serde::de::set(&mut key, "key", __value)?,
                "c3" => ::serde::de::set(&mut c3, "c3", __value)?,
                "cuv" => ::serde::de::set(&mut cuv, "cuv", __value)?,
                _ => {}
            }
        }
        Ok(AltIn {
            ty: ::serde::de::required(ty, "ty")?,
            approx: ::serde::de::required(approx, "approx")?,
            angle: ::serde::de::required(angle, "angle")?,
            key: key.unwrap_or_default(),
            c3: c3.unwrap_or_default(),
            cuv: cuv.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ty", "approx", "angle", "key", "c3", "cuv"]))
    }
}

#[derive(Debug, Clone)]
struct QueryIn {
    ty: u8,
    approx: f64,
    angle: f64,
    key: KeyIn,
    w3: bool,
    wuv: bool,
}

impl ::serde::Serialize for QueryIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("QueryIn", 6)?;
        __state.serialize_field("ty", &self.ty)?;
        __state.serialize_field("approx", &self.approx)?;
        __state.serialize_field("angle", &self.angle)?;
        __state.serialize_field("key", &self.key)?;
        __state.serialize_field("w3", &self.w3)?;
        __state.serialize_field("wuv", &self.wuv)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for QueryIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ty", "approx", "angle", "key", "w3", "wuv"];
        let mut ty = None;
        let mut approx = None;
        let mut angle = None;
        let mut key = None;
        let mut w3 = None;
        let mut wuv = None;
        for __entry in ::serde::de::fields(__content, "struct QueryIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ty" => ::serde::de::set(&mut ty, "ty", __value)?,
                "approx" => ::serde::de::set(&mut approx, "approx", __value)?,
                "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                "key" => ::serde::de::set(&mut key, "key", __value)?,
                "w3" => ::serde::de::set(&mut w3, "w3", __value)?,
                "wuv" => ::serde::de::set(&mut wuv, "wuv", __value)?,
                _ => {}
            }
        }
        Ok(QueryIn {
            ty: ::serde::de::required(ty, "ty")?,
            approx: ::serde::de::required(approx, "approx")?,
            angle: ::serde::de::required(angle, "angle")?,
            key: key.unwrap_or_default(),
            w3: ::serde::de::required(w3, "w3")?,
            wuv: ::serde::de::required(wuv, "wuv")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ty", "approx", "angle", "key", "w3", "wuv"]))
    }
}

#[derive(Debug, Clone)]
struct FirstGenIn {
    bbox: [[f64; 3]; 2],
    dom: [f64; 4],
}

impl ::serde::Serialize for FirstGenIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FirstGenIn", 2)?;
        __state.serialize_field("bbox", &self.bbox)?;
        __state.serialize_field("dom", &self.dom)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FirstGenIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["bbox", "dom"];
        let mut bbox = None;
        let mut dom = None;
        for __entry in ::serde::de::fields(__content, "struct FirstGenIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                _ => {}
            }
        }
        Ok(FirstGenIn {
            bbox: ::serde::de::required(bbox, "bbox")?,
            dom: ::serde::de::required(dom, "dom")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["bbox", "dom"]))
    }
}

/// A subdivision tree node.
#[derive(Debug, Clone)]
struct NodeIn {
    parent: i64,
    c1: i64,
    c2: i64,
    aux: u8,
    split: u8,
    marked: bool,
    class: u8,
    face: i64,
    dom: [f64; 4],
}

impl ::serde::Serialize for NodeIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("NodeIn", 9)?;
        __state.serialize_field("parent", &self.parent)?;
        __state.serialize_field("c1", &self.c1)?;
        __state.serialize_field("c2", &self.c2)?;
        __state.serialize_field("aux", &self.aux)?;
        __state.serialize_field("split", &self.split)?;
        __state.serialize_field("marked", &self.marked)?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("dom", &self.dom)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for NodeIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["parent", "c1", "c2", "aux", "split", "marked", "class", "face", "dom"];
        let mut parent = None;
        let mut c1 = None;
        let mut c2 = None;
        let mut aux = None;
        let mut split = None;
        let mut marked = None;
        let mut class = None;
        let mut face = None;
        let mut dom = None;
        for __entry in ::serde::de::fields(__content, "struct NodeIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "parent" => ::serde::de::set(&mut parent, "parent", __value)?,
                "c1" => ::serde::de::set(&mut c1, "c1", __value)?,
                "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                "aux" => ::serde::de::set(&mut aux, "aux", __value)?,
                "split" => ::serde::de::set(&mut split, "split", __value)?,
                "marked" => ::serde::de::set(&mut marked, "marked", __value)?,
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                _ => {}
            }
        }
        Ok(NodeIn {
            parent: ::serde::de::required(parent, "parent")?,
            c1: ::serde::de::required(c1, "c1")?,
            c2: ::serde::de::required(c2, "c2")?,
            aux: ::serde::de::required(aux, "aux")?,
            split: ::serde::de::required(split, "split")?,
            marked: marked.unwrap_or_default(),
            class: class.unwrap_or_default(),
            face: face.unwrap_or_else(no_face),
            dom: ::serde::de::required(dom, "dom")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["parent", "c1", "c2", "aux", "split", "marked", "class", "face", "dom"]))
    }
}

fn no_face() -> i64 {
    -1
}

/// One subdivision program step.
#[derive(Debug, Clone)]
enum ProgIn {
    Find {
        class: u8,
        stack: Vec<usize>,
    },
    Region {
        node: usize,
    },
    Mark,
    Set {
        node: usize,
        marked: bool,
        class: u8,
        face: i64,
    },
    Dump,
    FirstPatch {
        node: usize,
    },
}

impl ::serde::Serialize for ProgIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ProgIn::Find { class, stack } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 3)?;
                __state.serialize_field("p", &"find")?;
                __state.serialize_field("class", class)?;
                __state.serialize_field("stack", stack)?;
                __state.end()
            }
            ProgIn::Region { node } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 2)?;
                __state.serialize_field("p", &"region")?;
                __state.serialize_field("node", node)?;
                __state.end()
            }
            ProgIn::Mark => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 1)?;
                __state.serialize_field("p", &"mark")?;
                __state.end()
            }
            ProgIn::Set { node, marked, class, face } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 5)?;
                __state.serialize_field("p", &"set")?;
                __state.serialize_field("node", node)?;
                __state.serialize_field("marked", marked)?;
                __state.serialize_field("class", class)?;
                __state.serialize_field("face", face)?;
                __state.end()
            }
            ProgIn::Dump => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 1)?;
                __state.serialize_field("p", &"dump")?;
                __state.end()
            }
            ProgIn::FirstPatch { node } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ProgIn", 2)?;
                __state.serialize_field("p", &"first_patch")?;
                __state.serialize_field("node", node)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ProgIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["find", "region", "mark", "set", "dump", "first_patch"];
        let (__variant, __content) = ::serde::de::tagged(__content, "p", "internally tagged enum ProgIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "find" => {
                const __FIELDS: &[&str] = &["class", "stack"];
                let mut class = None;
                let mut stack = None;
                for __entry in ::serde::de::fields(__content, "struct variant ProgIn::Find", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        "stack" => ::serde::de::set(&mut stack, "stack", __value)?,
                        _ => {}
                    }
                }
                Ok(ProgIn::Find {
                    class: ::serde::de::required(class, "class")?,
                    stack: ::serde::de::required(stack, "stack")?,
                })
            }
            "region" => {
                const __FIELDS: &[&str] = &["node"];
                let mut node = None;
                for __entry in ::serde::de::fields(__content, "struct variant ProgIn::Region", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "node" => ::serde::de::set(&mut node, "node", __value)?,
                        _ => {}
                    }
                }
                Ok(ProgIn::Region {
                    node: ::serde::de::required(node, "node")?,
                })
            }
            "mark" => Ok(ProgIn::Mark),
            "set" => {
                const __FIELDS: &[&str] = &["node", "marked", "class", "face"];
                let mut node = None;
                let mut marked = None;
                let mut class = None;
                let mut face = None;
                for __entry in ::serde::de::fields(__content, "struct variant ProgIn::Set", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "node" => ::serde::de::set(&mut node, "node", __value)?,
                        "marked" => ::serde::de::set(&mut marked, "marked", __value)?,
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        "face" => ::serde::de::set(&mut face, "face", __value)?,
                        _ => {}
                    }
                }
                Ok(ProgIn::Set {
                    node: ::serde::de::required(node, "node")?,
                    marked: ::serde::de::required(marked, "marked")?,
                    class: ::serde::de::required(class, "class")?,
                    face: ::serde::de::required(face, "face")?,
                })
            }
            "dump" => Ok(ProgIn::Dump),
            "first_patch" => {
                const __FIELDS: &[&str] = &["node"];
                let mut node = None;
                for __entry in ::serde::de::fields(__content, "struct variant ProgIn::FirstPatch", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "node" => ::serde::de::set(&mut node, "node", __value)?,
                        _ => {}
                    }
                }
                Ok(ProgIn::FirstPatch {
                    node: ::serde::de::required(node, "node")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    Plane3 {
        p: [[f64; 3]; 3],
        tol: f64,
    },
    Halfspace {
        base: [f64; 3],
        normal: [f64; 3],
    },
    BPlanes {
        dom: [f64; 4],
        index: usize,
    },
    BezApprox {
        dom: [f64; 4],
    },
    SizeCorners {
        c: [[f64; 3]; 4],
    },
    SizeSurf {
        dom: [f64; 4],
    },
    Corners {
        dom: [f64; 4],
        bez: Option<InlineSrf>,
    },
    Alt {
        alts: Vec<AltIn>,
        queries: Vec<QueryIn>,
    },
    TreeTop {
        nu: usize,
        nv: usize,
        nodes: Vec<FirstGenIn>,
    },
    Subdiv {
        tree: Vec<NodeIn>,
        prog: Vec<ProgIn>,
    },
    Cont {
        u: Vec<u8>,
        v: Vec<u8>,
        dom: [f64; 4],
    },
    Iso {
        cache: [f64; 4],
        calls: Vec<([f64; 4], f64)>,
    },
    Polar {
        tree: Vec<NodeIn>,
        nodes: Vec<usize>,
    },
    Misc {
        dom: [f64; 4],
        test: bool,
        uv: [f64; 2],
    },
    Face,
    Cull {
        v: Vec<f64>,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::Plane3 { p, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"plane3")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Halfspace { base, normal } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"halfspace")?;
                __state.serialize_field("base", base)?;
                __state.serialize_field("normal", normal)?;
                __state.end()
            }
            OpIn::BPlanes { dom, index } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"b_planes")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("index", index)?;
                __state.end()
            }
            OpIn::BezApprox { dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"bez_approx")?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            OpIn::SizeCorners { c } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"size_corners")?;
                __state.serialize_field("c", c)?;
                __state.end()
            }
            OpIn::SizeSurf { dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"size_surf")?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            OpIn::Corners { dom, bez } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2 + usize::from(!Option::is_none(bez)))?;
                __state.serialize_field("op", &"corners")?;
                __state.serialize_field("dom", dom)?;
                if !Option::is_none(bez) {
                    __state.serialize_field("bez", bez)?;
                }
                __state.end()
            }
            OpIn::Alt { alts, queries } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"alt")?;
                __state.serialize_field("alts", alts)?;
                __state.serialize_field("queries", queries)?;
                __state.end()
            }
            OpIn::TreeTop { nu, nv, nodes } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"tree_top")?;
                __state.serialize_field("nu", nu)?;
                __state.serialize_field("nv", nv)?;
                __state.serialize_field("nodes", nodes)?;
                __state.end()
            }
            OpIn::Subdiv { tree, prog } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"subdiv")?;
                __state.serialize_field("tree", tree)?;
                __state.serialize_field("prog", prog)?;
                __state.end()
            }
            OpIn::Cont { u, v, dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"cont")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            OpIn::Iso { cache, calls } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"iso")?;
                __state.serialize_field("cache", cache)?;
                __state.serialize_field("calls", calls)?;
                __state.end()
            }
            OpIn::Polar { tree, nodes } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"polar")?;
                __state.serialize_field("tree", tree)?;
                __state.serialize_field("nodes", nodes)?;
                __state.end()
            }
            OpIn::Misc { dom, test, uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"misc")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("test", test)?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::Face => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"face")?;
                __state.end()
            }
            OpIn::Cull { v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"cull")?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["plane3", "halfspace", "b_planes", "bez_approx", "size_corners", "size_surf", "corners", "alt", "tree_top", "subdiv", "cont", "iso", "polar", "misc", "face", "cull"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "plane3" => {
                const __FIELDS: &[&str] = &["p", "tol"];
                let mut p = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Plane3", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Plane3 {
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "halfspace" => {
                const __FIELDS: &[&str] = &["base", "normal"];
                let mut base = None;
                let mut normal = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Halfspace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "base" => ::serde::de::set(&mut base, "base", __value)?,
                        "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Halfspace {
                    base: ::serde::de::required(base, "base")?,
                    normal: ::serde::de::required(normal, "normal")?,
                })
            }
            "b_planes" => {
                const __FIELDS: &[&str] = &["dom", "index"];
                let mut dom = None;
                let mut index = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::BPlanes", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::BPlanes {
                    dom: ::serde::de::required(dom, "dom")?,
                    index: ::serde::de::required(index, "index")?,
                })
            }
            "bez_approx" => {
                const __FIELDS: &[&str] = &["dom"];
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::BezApprox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::BezApprox {
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "size_corners" => {
                const __FIELDS: &[&str] = &["c"];
                let mut c = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SizeCorners", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SizeCorners {
                    c: ::serde::de::required(c, "c")?,
                })
            }
            "size_surf" => {
                const __FIELDS: &[&str] = &["dom"];
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SizeSurf", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SizeSurf {
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "corners" => {
                const __FIELDS: &[&str] = &["dom", "bez"];
                let mut dom = None;
                let mut bez = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Corners", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "bez" => ::serde::de::set(&mut bez, "bez", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Corners {
                    dom: ::serde::de::required(dom, "dom")?,
                    bez: bez.unwrap_or_default(),
                })
            }
            "alt" => {
                const __FIELDS: &[&str] = &["alts", "queries"];
                let mut alts = None;
                let mut queries = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Alt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "alts" => ::serde::de::set(&mut alts, "alts", __value)?,
                        "queries" => ::serde::de::set(&mut queries, "queries", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Alt {
                    alts: ::serde::de::required(alts, "alts")?,
                    queries: ::serde::de::required(queries, "queries")?,
                })
            }
            "tree_top" => {
                const __FIELDS: &[&str] = &["nu", "nv", "nodes"];
                let mut nu = None;
                let mut nv = None;
                let mut nodes = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TreeTop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "nu" => ::serde::de::set(&mut nu, "nu", __value)?,
                        "nv" => ::serde::de::set(&mut nv, "nv", __value)?,
                        "nodes" => ::serde::de::set(&mut nodes, "nodes", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TreeTop {
                    nu: ::serde::de::required(nu, "nu")?,
                    nv: ::serde::de::required(nv, "nv")?,
                    nodes: ::serde::de::required(nodes, "nodes")?,
                })
            }
            "subdiv" => {
                const __FIELDS: &[&str] = &["tree", "prog"];
                let mut tree = None;
                let mut prog = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Subdiv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tree" => ::serde::de::set(&mut tree, "tree", __value)?,
                        "prog" => ::serde::de::set(&mut prog, "prog", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Subdiv {
                    tree: ::serde::de::required(tree, "tree")?,
                    prog: ::serde::de::required(prog, "prog")?,
                })
            }
            "cont" => {
                const __FIELDS: &[&str] = &["u", "v", "dom"];
                let mut u = None;
                let mut v = None;
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Cont", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Cont {
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "iso" => {
                const __FIELDS: &[&str] = &["cache", "calls"];
                let mut cache = None;
                let mut calls = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Iso", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "cache" => ::serde::de::set(&mut cache, "cache", __value)?,
                        "calls" => ::serde::de::set(&mut calls, "calls", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Iso {
                    cache: ::serde::de::required(cache, "cache")?,
                    calls: ::serde::de::required(calls, "calls")?,
                })
            }
            "polar" => {
                const __FIELDS: &[&str] = &["tree", "nodes"];
                let mut tree = None;
                let mut nodes = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Polar", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tree" => ::serde::de::set(&mut tree, "tree", __value)?,
                        "nodes" => ::serde::de::set(&mut nodes, "nodes", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Polar {
                    tree: ::serde::de::required(tree, "tree")?,
                    nodes: ::serde::de::required(nodes, "nodes")?,
                })
            }
            "misc" => {
                const __FIELDS: &[&str] = &["dom", "test", "uv"];
                let mut dom = None;
                let mut test = None;
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Misc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "test" => ::serde::de::set(&mut test, "test", __value)?,
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Misc {
                    dom: ::serde::de::required(dom, "dom")?,
                    test: ::serde::de::required(test, "test")?,
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "face" => Ok(OpIn::Face),
            "cull" => {
                const __FIELDS: &[&str] = &["v"];
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Cull", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Cull {
                    v: ::serde::de::required(v, "v")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    srf: Option<BssIn>,
    op: OpIn,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeMap as _;
        let mut __state = __serializer.serialize_map(None)?;
        if !Option::is_none(&self.srf) {
            __state.serialize_entry(&"srf", &self.srf)?;
        }
        {
            ::serde::Serialize::serialize(&self.op, ::serde::__private::FlatSerializer(&mut __state))?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["srf"];
        let mut srf = None;
        let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                _ => __rest.push((__key, __value.held())),
            }
        }
        let op = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
        Ok(Inputs {
            srf: srf.unwrap_or_default(),
            op,
        })
    }
}

// ---- file readers -------------------------------------------------------------------

fn numbers(path: &str) -> Result<Vec<f64>, HarnessError> {
    let text = std::fs::read_to_string(path).map_err(|e| harness(format!("{path}: {e}")))?;
    text.split_whitespace()
        .map(|t| {
            t.parse::<f64>()
                .map_err(|e| harness(format!("{path}: {e}")))
        })
        .collect()
}

fn int(path: &str, v: f64) -> Result<usize, HarnessError> {
    if v.fract() != 0.0 || v < 0.0 {
        return Err(harness(format!("{path}: bad count {v}")));
    }
    Ok(v as usize)
}

/// Reads an upstream `.sms` text file: `n m`, `p q`, rational flag, `(n+1)(m+1)`
/// points (`x y z`, or `wx wy wz w` when rational, v index fastest), `n+p+2` u knots,
/// `m+q+2` v knots.
pub(crate) fn read_sms(path: &str) -> Result<InlineSrf, HarnessError> {
    let v = numbers(path)?;
    let mut it = v.into_iter();
    let mut num = || {
        it.next()
            .ok_or_else(|| harness(format!("{path}: truncated")))
    };
    let n = int(path, num()?)?;
    let m = int(path, num()?)?;
    let p = int(path, num()?)?;
    let q = int(path, num()?)?;
    let rat = num()? != 0.0;
    let mut net = Vec::with_capacity(n + 1);
    for _ in 0..=n {
        let mut row = Vec::with_capacity(m + 1);
        for _ in 0..=m {
            let (x, y, z) = (num()?, num()?, num()?);
            let w = if rat { num()? } else { NOW };
            row.push([x, y, z, w]);
        }
        net.push(row);
    }
    let u = (0..n + p + 2)
        .map(|_| num())
        .collect::<Result<Vec<_>, _>>()?;
    let v = (0..m + q + 2)
        .map(|_| num())
        .collect::<Result<Vec<_>, _>>()?;
    Ok(InlineSrf { net, p, q, u, v })
}

pub(crate) fn srf(s: &SrfIn) -> Result<InlineSrf, HarnessError> {
    match s {
        SrfIn::File { sms } => read_sms(sms),
        SrfIn::Inline(i) => Ok(i.clone()),
    }
}

pub(crate) fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

// ---- records ------------------------------------------------------------------------

fn to_output(flat: &[f64]) -> Output {
    let (status, rest) = flat
        .split_first()
        .map_or((f64::NAN, &[][..]), |(s, r)| (*s, r));
    Output::new()
        .values("status", vec![status])
        .values("out", rest.to_vec())
}

// ---- Rust side ----------------------------------------------------------------------

pub(crate) fn surface_of(s: &InlineSrf) -> Result<NlSurface, HarnessError> {
    let net = s
        .net
        .iter()
        .map(|r| {
            r.iter()
                .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
                .collect()
        })
        .collect();
    NlSurface::new(net, s.p, s.q, s.u.clone(), s.v.clone())
        .map_err(|e| harness(format!("surface input: {e}")))
}

pub(crate) fn bss_of(b: &BssIn) -> Result<BSplineSurface, HarnessError> {
    let mut s = BSplineSurface::from_nurb(surface_of(&srf(&b.srf)?)?, false);
    *s.out_of_bounds_enabled_mut() = b.oob;
    let form = BSplineSurfaceForm::from_code(u64::from(b.form))
        .ok_or_else(|| harness(format!("bad form {}", b.form)))?;
    s.set_b_spline_surface_form(form);
    Ok(s)
}

pub(crate) fn curve_of(c: &CrvIn) -> Result<BSplineCurve, HarnessError> {
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    let cur = Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve input: {e}")))?;
    Ok(BSplineCurve::from_nurb(cur, c.dim, false))
}

fn continuity_of(v: u8) -> Result<ContinuityType, HarnessError> {
    use ContinuityType as C;
    Ok(match v {
        0 => C::Undefined,
        1 => C::Discontinuous,
        2 => C::C0,
        3 => C::G1,
        4 => C::G1R,
        5 => C::G1G2,
        6 => C::G1G2G3,
        7 => C::C1,
        8 => C::C1G2,
        9 => C::C1G2G3,
        10 => C::C1C2,
        11 => C::C1C2G3,
        12 => C::C1C2C3,
        13 => C::CInfinity,
        _ => return Err(harness(format!("bad continuity {v}"))),
    })
}

fn class_of(v: u8) -> Result<NodeClass, HarnessError> {
    Ok(match v {
        0 => NodeClass::Unknown,
        1 => NodeClass::Inside,
        2 => NodeClass::Outside,
        3 => NodeClass::OnBoundary,
        _ => return Err(harness(format!("bad class {v}"))),
    })
}

fn split_of(v: u8) -> SplitDir {
    match v {
        0 => SplitDir::U,
        1 => SplitDir::V,
        _ => SplitDir::Unknown,
    }
}

fn split_code(s: SplitDir) -> f64 {
    match s {
        SplitDir::U => 0.0,
        SplitDir::V => 1.0,
        SplitDir::Unknown => 2.0,
    }
}

pub(crate) fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

pub(crate) fn dom_of(d: [f64; 4]) -> Extent2d {
    Extent2d::from_bounds(d[0], d[1], d[2], d[3])
}

fn box_of(b: [[f64; 3]; 2]) -> Extent3d {
    let mut e = Extent3d::new();
    e.add_point(v3(b[0]));
    e.add_point(v3(b[1]));
    e
}

fn link(i: i64) -> Option<NodeId> {
    usize::try_from(i).ok().map(NodeId)
}

fn obj(i: i64) -> Option<i64> {
    (i >= 0).then_some(i)
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
pub(crate) fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

pub(crate) fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn push2(o: &mut Vec<f64>, v: Vec2) {
    o.extend([v.x, v.y]);
}

pub(crate) fn push_dom(o: &mut Vec<f64>, d: &Extent2d) {
    o.extend([d.min().x, d.min().y, d.max().x, d.max().y]);
}

pub(crate) fn push_box(o: &mut Vec<f64>, b: &Extent3d) {
    push3(o, b.min());
    push3(o, b.max());
}

fn dump_curve(o: &mut Vec<f64>, c: &BSplineCurve) {
    o.push(c.dim() as f64);
    o.push(flag(c.gw_nurb().is_some()));
    if let Some(cur) = c.gw_nurb() {
        o.extend([cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
        for p in cur.cpts() {
            o.extend([p.x, p.y, p.z, p.w]);
        }
        o.extend_from_slice(cur.knots());
    }
}

/// An iso curve as the shim dumps it: the NURB of its `SmBSplineCurve` part (the base of
/// the `SmLine` of a plane or of the `SmCircle` of a sweep).
fn dump_iso_curve(o: &mut Vec<f64>, c: &SmCurve) -> Result<(), HarnessError> {
    match c.kind() {
        CurveKind::BSpline(b) => dump_curve(o, b),
        CurveKind::Line(l) => dump_curve(o, l.base()),
        CurveKind::Ellipse(e) => dump_curve(o, e.base()),
        _ => return Err(harness("iso curve is not a B-spline kind")),
    }
    Ok(())
}

fn dump_curve_list(o: &mut Vec<f64>, l: Option<&Vec<SmCurve>>) -> Result<(), HarnessError> {
    let Some(l) = l else {
        o.push(0.0);
        return Ok(());
    };
    o.push(l.len() as f64);
    for c in l {
        match c.kind() {
            CurveKind::BSpline(b) => dump_curve(o, b),
            _ => return Err(harness("copied curve is not a B-spline")),
        }
    }
    Ok(())
}

fn dump_polar(o: &mut Vec<f64>, b: &PolarBox) {
    o.push(f64::from(b.state().code()));
    if b.state() == PolarBoxState::Uninitialized {
        return;
    }
    for v in b.basis() {
        push3(o, *v);
    }
    push_dom(o, &b.domain());
}

pub(crate) fn key_of(k: &KeyIn) -> AltCacheKey {
    AltCacheKey {
        vec: k.vec.map(v3),
        boolean: k.b,
        long: k.l,
        double: k.d,
        pointer: k.p.and_then(|p| u64::try_from(p).ok()),
    }
}

pub(crate) fn alt_type(t: u8) -> AltSrfCacheType {
    if t == 0 {
        AltSrfCacheType::Silhouette
    } else {
        AltSrfCacheType::TrimmedSilhouette
    }
}

pub(crate) fn curves_of(c: Option<&Vec<CrvIn>>) -> Result<Option<Vec<SmCurve>>, HarnessError> {
    c.map(|v| {
        v.iter()
            .map(|c| curve_of(c).map(SmCurve::from))
            .collect::<Result<Vec<_>, _>>()
    })
    .transpose()
}

/// The outcome of a Rust op: the record, or an operation error (its status ends the
/// record unless the op already wrote it).
type Run = Result<Vec<f64>, SolidError>;

/// A cache of `s` over its natural domain.
fn cache_of(s: &BSplineSurface, dom: Option<Extent2d>) -> SurfaceCache<i64> {
    let surface = Surface::from(s.copy());
    // (runner helper without a kernel in scope)
    let d = dom.unwrap_or_else(|| surface.natural_uv_domain_if_built());
    let mut c = SurfaceCache::new(surface, d, SurfaceCacheOptions::default());
    c.set_surface_handle(Some(SURFACE_HANDLE));
    c
}

/// Builds the decomposition tree of `t` in `cache` (node 0 the top).
fn build_tree(cache: &mut SurfaceCache<i64>, t: &[NodeIn]) -> Result<(), HarnessError> {
    let mut tree: Tree<i64> = Tree::new(Some(TreeOwner::SurfaceCache));
    let mut patches = Vec::new();
    let mut auxs = Vec::new();
    for (k, n) in t.iter().enumerate() {
        let aux_type = AuxDataType::from_code(i32::from(n.aux))
            .ok_or_else(|| harness(format!("bad aux type {}", n.aux)))?;
        let data = BezierAux2d {
            uv_domain: dom_of(n.dom),
            owning_tree_node: Some(NodeId(k)),
            ..BezierAux2d::default()
        };
        let slot = if aux_type == AuxDataType::BezierSurface {
            patches.push(BezierPatch {
                aux: data,
                ..BezierPatch::default()
            });
            patches.len() - 1
        } else {
            auxs.push(data);
            auxs.len() - 1
        };
        tree.add_node(TreeNode {
            parent: link(n.parent),
            child1: link(n.c1),
            child2: link(n.c2),
            aux_type,
            data: NodeData::Surface(SurfaceAux {
                split_dir: split_of(n.split),
                is_marked: n.marked,
                node_class: class_of(n.class)?,
                face: obj(n.face),
                surface: Some(SURFACE_HANDLE),
                slot: Some(slot),
            }),
            geom_type: NodeGeomType::Default,
            ..TreeNode::new()
        });
    }
    tree.set_top_node(Some(NodeId(0)));
    *cache.patches_mut() = patches;
    *cache.auxs_mut() = auxs;
    cache.set_tree(Some(tree));
    Ok(())
}

fn tree_of(cache: &SurfaceCache<i64>) -> Result<&Tree<i64>, HarnessError> {
    cache.tree().ok_or_else(|| harness("no tree"))
}

fn idx(n: Option<NodeId>) -> f64 {
    n.map_or(-1.0, |n| n.0 as f64)
}

#[allow(clippy::too_many_lines)]
fn rust_op(i: &Inputs) -> Result<Run, HarnessError> {
    let k = Kernel::default();
    let bss = i.srf.as_ref().map(bss_of).transpose()?;
    let need = || bss.as_ref().ok_or_else(|| harness("missing surface"));
    let mut o = vec![0.0];
    let run: Run = match &i.op {
        OpIn::Plane3 { p, tol } => {
            sc::compute_plane_from_3_points(v3(p[0]), v3(p[1]), v3(p[2]), *tol).map(|r| {
                o.push(flag(r.plane_exists));
                o.push(flag(r.collinear));
                if let (true, Some(b), Some(n)) = (r.plane_exists, r.base, r.normal) {
                    push3(&mut o, b);
                    push3(&mut o, n);
                }
                o
            })
        }
        OpIn::Cull { v } => {
            let mut a = v.clone();
            sc::cull_array(&mut a);
            o.push(a.len() as f64);
            o.extend(a);
            Ok(o)
        }
        OpIn::Halfspace { base, normal } => {
            sc::check_bounding_plane_separating_halfspace(need()?, v3(*base), v3(*normal)).map(
                |(sep, inv)| {
                    o.push(flag(sep));
                    o.push(flag(inv));
                    o
                },
            )
        }
        OpIn::BPlanes { dom, index } => {
            let surface = Surface::from(need()?.copy());
            let mut bp = PatchBoundaryBoundingPlanes::new(dom_of(*dom));
            o.clear();
            match bp.create_boundary_curve_for_index(&k, &surface, *index) {
                Ok(c) => {
                    o.push(0.0);
                    dump_iso_curve(&mut o, &c)?;
                }
                Err(e) if e.is_unported() => return Ok(Err(e)),
                Err(e) => o.push(status(&e)),
            }
            for i in 0..4 {
                let (a, b) = bp.boundary_uv_end_points(i);
                push2(&mut o, a);
                push2(&mut o, b);
            }
            match bp.compute_bounding_planes(&k, &surface) {
                Ok(()) => {
                    o.push(0.0);
                    o.push(flag(bp.are_planes_computed()));
                    for i in 0..4 {
                        o.push(flag(bp.is_boundary_degenerate(i)));
                        o.push(flag(bp.is_boundary_planar(i)));
                        if let Some((b, n, s, t)) = bp.plane(i) {
                            push3(&mut o, b);
                            push3(&mut o, n);
                            o.push(t);
                            for p in s {
                                push3(&mut o, p);
                            }
                        }
                    }
                    Ok(o)
                }
                Err(e) if e.is_unported() => Err(e),
                Err(e) => {
                    o.push(status(&e));
                    Ok(o)
                }
            }
        }
        OpIn::BezApprox { dom } => {
            let surface = Surface::from(need()?.copy());
            let mut bez =
                allocate_nurb_surface(3, 3, 3, 3, 7, 7).map_err(|e| harness(e.to_string()))?;
            sc::compute_bezier_approximation(&k, &surface, &dom_of(*dom), &mut bez).map(|()| {
                for row in bez.rows() {
                    for p in row {
                        o.extend([p.x, p.y, p.z, p.w]);
                    }
                }
                o.extend_from_slice(bez.u_knots());
                o.extend_from_slice(bez.v_knots());
                o
            })
        }
        OpIn::SizeCorners { c } => {
            let s = SurfaceCache::<i64>::size_tolerances_from_corners(
                v3(c[0]),
                v3(c[1]),
                v3(c[2]),
                v3(c[3]),
            );
            push2(&mut o, s.aspect_ratio);
            push2(&mut o, s.max_side_length_3d);
            push2(&mut o, s.min_side_length_3d);
            Ok(o)
        }
        OpIn::SizeSurf { dom } => {
            let surface = Surface::from(need()?.copy());
            SurfaceCache::<i64>::size_tolerances_from_surface(&k, &surface, &dom_of(*dom)).map(
                |s| {
                    push2(&mut o, s.aspect_ratio);
                    push2(&mut o, s.max_side_length_3d);
                    push2(&mut o, s.min_side_length_3d);
                    o
                },
            )
        }
        OpIn::Corners { dom, bez } => {
            let cache = cache_of(need()?, None);
            let nurb = bez.as_ref().map(surface_of).transpose()?;
            cache.corners(&k, nurb.as_ref(), &dom_of(*dom)).map(|c| {
                for p in [c.u0v0, c.u1v0, c.u1v1, c.u0v1] {
                    push3(&mut o, p);
                }
                push_dom(
                    &mut o,
                    &c.domain
                        .unwrap_or_else(|| Extent2d::from_bounds(0.0, 0.0, 0.0, 0.0)),
                );
                o
            })
        }
        OpIn::Alt { alts, queries } => {
            let mut cache = cache_of(need()?, None);
            for a in alts {
                cache.alt_caches_mut().push(AltSrfCache::new(
                    curves_of(a.c3.as_ref())?,
                    curves_of(a.cuv.as_ref())?,
                    alt_type(a.ty),
                    a.approx,
                    a.angle,
                    &key_of(&a.key),
                ));
            }
            o.clear();
            o.push(0.0);
            for q in queries {
                let key = key_of(&q.key);
                for a in cache.alt_caches() {
                    o.push(flag(a.match_cache(alt_type(q.ty), q.approx, q.angle, &key)));
                    let (copies, st) = a.copy_of_curves_partial(q.w3, q.wuv);
                    o.push(match &st {
                        Ok(()) => 0.0,
                        Err(e) => status(e),
                    });
                    o.push(copies.curves_3d.as_ref().map_or(0.0, |v| v.len() as f64));
                    o.push(copies.curves_uv.as_ref().map_or(0.0, |v| v.len() as f64));
                }
                match cache.has_cached_curves(alt_type(q.ty), q.approx, q.angle, &key, q.w3, q.wuv)
                {
                    Ok(Some(c)) => {
                        o.push(1.0);
                        dump_curve_list(&mut o, c.curves_3d.as_ref())?;
                        dump_curve_list(&mut o, c.curves_uv.as_ref())?;
                    }
                    Ok(None) => o.extend([0.0, 0.0, 0.0]),
                    Err(e) => return Ok(Err(e)),
                }
            }
            Ok(o)
        }
        OpIn::TreeTop { nu, nv, nodes } => {
            let mut cache = cache_of(need()?, None);
            let mut tree: Tree<i64> = Tree::new(Some(TreeOwner::SurfaceCache));
            let mut first = Vec::new();
            for (k, n) in nodes.iter().enumerate() {
                let id = tree.add_node(TreeNode {
                    parent: None,
                    child1: None,
                    child2: None,
                    bbox: box_of(n.bbox),
                    aux_type: AuxDataType::BezierSurface,
                    data: NodeData::Surface(SurfaceAux {
                        split_dir: SplitDir::Unknown,
                        is_marked: false,
                        node_class: NodeClass::Unknown,
                        face: None,
                        surface: Some(SURFACE_HANDLE),
                        slot: Some(k),
                    }),
                    geom_type: NodeGeomType::Default,
                });
                cache.patches_mut().push(BezierPatch {
                    aux: BezierAux2d {
                        uv_domain: dom_of(n.dom),
                        owning_tree_node: Some(id),
                        ..BezierAux2d::default()
                    },
                    ..BezierPatch::default()
                });
                first.push(id);
            }
            cache.set_tree(Some(tree));
            match cache.build_tree_top(&first, *nu, *nv) {
                Ok(()) => {}
                Err(e) => return Ok(Err(e)),
            }
            let tree = tree_of(&cache)?;
            o.push(idx(tree.top_node()));
            o.push(tree.nodes().len() as f64);
            for (k, n) in tree.nodes().iter().enumerate() {
                o.extend([idx(n.parent), idx(n.child1), idx(n.child2)]);
                o.push(f64::from(n.aux_type.code()));
                o.push(f64::from(n.geom_type.code()));
                let NodeData::Surface(a) = n.data else {
                    return Err(harness("node without surface data"));
                };
                o.push(split_code(a.split_dir));
                o.push(flag(a.is_marked));
                o.push(f64::from(a.node_class.code()));
                o.push(flag(a.surface.is_some()));
                let aux = match cache.aux(NodeId(k)) {
                    Ok(x) => x,
                    Err(e) => return Ok(Err(e)),
                };
                o.push(idx(aux.owning_tree_node));
                push_box(&mut o, &n.bbox);
                push_dom(&mut o, aux.uv_domain());
            }
            o.push(cache.patch_count() as f64);
            for i in 0..*nu {
                for j in 0..*nv {
                    let found = match cache.patch_at(i, j, *nu, *nv) {
                        Ok(p) => cache
                            .patches()
                            .iter()
                            .position(|x| std::ptr::eq(x, p))
                            .map_or(-1.0, |x| x as f64),
                        Err(_) => -1.0,
                    };
                    o.push(found);
                }
            }
            Ok(o)
        }
        OpIn::Subdiv { tree, prog } => {
            let mut cache = cache_of(need()?, None);
            build_tree(&mut cache, tree)?;
            for p in prog {
                match p {
                    ProgIn::Find { class, stack } => {
                        let mut st: Vec<NodeId> = stack.iter().map(|&s| NodeId(s)).collect();
                        match cache.find_unmarked_leaf_node(class_of(*class)?, &mut st) {
                            Ok(f) => o.push(idx(f)),
                            Err(e) => return Err(harness(format!("find: {e}"))),
                        }
                    }
                    ProgIn::Region { node } => match cache.connected_region(NodeId(*node)) {
                        Ok(r) => {
                            o.push(r.nodes.len() as f64);
                            o.extend(r.nodes.iter().map(|n| n.0 as f64));
                            o.push(idx(r.classified_neighbor));
                        }
                        Err(e) => return Err(harness(format!("region: {e}"))),
                    },
                    ProgIn::Mark => match cache.mark_face_containment(&k) {
                        Ok(()) => o.push(0.0),
                        Err(e) if e.is_unported() => return Ok(Err(e)),
                        Err(e) => o.push(status(&e)),
                    },
                    ProgIn::Set {
                        node,
                        marked,
                        class,
                        face,
                    } => {
                        let t = cache.tree_mut().ok_or_else(|| harness("no tree"))?;
                        let n = t
                            .node_mut(NodeId(*node))
                            .map_err(|e| harness(e.to_string()))?;
                        if let NodeData::Surface(a) = &mut n.data {
                            a.is_marked = *marked;
                            a.node_class = class_of(*class)?;
                            a.face = obj(*face);
                        }
                    }
                    ProgIn::FirstPatch { node } => {
                        let own = match cache.surface().kind() {
                            SurfaceKind::BSpline(b) => b.gw_nurb(),
                            SurfaceKind::ProceduralBlend(pb) => pb.net().gw_nurb(),
                            SurfaceKind::BallPatch(bp) => bp.net().gw_nurb(),
                            SurfaceKind::CurveBounded(_)
                            | SurfaceKind::Plane(_)
                            | SurfaceKind::Cone(_)
                            | SurfaceKind::Sphere(_)
                            | SurfaceKind::Torus(_)
                            | SurfaceKind::SurfOfRevolution(_)
                            | SurfaceKind::SurfOfExtrusion(_)
                            | SurfaceKind::Step(_)
                            | SurfaceKind::OffsetSurface(_)
                            | SurfaceKind::SrfInVolume(_) => None,
                        };
                        match cache.first_bezier_patch(NodeId(*node)) {
                            Ok(None) => o.push(0.0),
                            Ok(Some(p)) => {
                                o.push(if own.is_some_and(|q| std::ptr::eq(p, q)) {
                                    1.0
                                } else {
                                    2.0
                                });
                            }
                            Err(e) => return Err(harness(format!("first patch: {e}"))),
                        }
                    }
                    ProgIn::Dump => {
                        for n in tree_of(&cache)?.nodes() {
                            if let NodeData::Surface(a) = n.data {
                                o.push(flag(a.is_marked));
                                o.push(f64::from(a.node_class.code()));
                                o.push(a.face.map_or(-1.0, |f| f as f64));
                            }
                        }
                    }
                }
            }
            // a subdivision record has no status: drop the leading 0
            o.remove(0);
            Ok(o)
        }
        OpIn::Cont { u, v, dom } => {
            let mut cache = cache_of(need()?, None);
            let uc = u
                .iter()
                .map(|&c| continuity_of(c))
                .collect::<Result<Vec<_>, _>>()?;
            let vc = v
                .iter()
                .map(|&c| continuity_of(c))
                .collect::<Result<Vec<_>, _>>()?;
            cache.set_continuities(uc, vc);
            cache.surface_continuity(&dom_of(*dom)).map(|c| {
                o.push(f64::from(c as i32));
                o
            })
        }
        OpIn::Iso { cache: cd, calls } => {
            let mut cache = cache_of(need()?, Some(dom_of(*cd)));
            for (d, tol) in calls {
                match cache.iso_boundary_curves(&k, &dom_of(*d), *tol) {
                    Ok(r) => {
                        o.push(0.0);
                        o.push(flag(r.cached));
                        for c in &r.curves {
                            dump_iso_curve(&mut o, c)?;
                        }
                    }
                    Err(e) if e.is_unported() => return Ok(Err(e)),
                    Err(e) => o.push(status(&e)),
                }
                o.push(cache.iso_curve_tolerance());
            }
            Ok(o)
        }
        OpIn::Polar { tree, nodes } => {
            let mut cache = cache_of(need()?, None);
            build_tree(&mut cache, tree)?;
            for &n in nodes {
                match cache.polar_box(&k, NodeId(n)) {
                    Ok(b) => dump_polar(&mut o, &b),
                    Err(e) => return Ok(Err(e)),
                }
            }
            for k in 0..tree.len() {
                let a = cache.aux(NodeId(k)).map_err(|e| harness(e.to_string()))?;
                o.push(f64::from(a.polar_box_stored().state().code()));
            }
            Ok(o)
        }
        OpIn::Misc { dom, test, uv } => {
            let mut cache = cache_of(need()?, Some(dom_of(*dom)));
            cache.point_test_enabled = *test;
            o.push(cache.type_code() as f64);
            for t in [15100, 11001, 15001, 15120] {
                o.push(flag(cache.is_kind_of(t)));
            }
            o.push(flag(cache.process_boundary_curves()));
            o.push(cache.patch_count() as f64);
            o.push(0.0);
            match cache.point_test(Point2::new(uv[0], uv[1])) {
                Ok(valid) => o.push(flag(valid)),
                Err(e) => return Ok(Err(e)),
            }
            let st = |r: solidcore::Result<()>| r.map_or_else(|e| status(&e), |()| 0.0);
            o.push(st(cache
                .point_classify(Point2::new(uv[0], uv[1]), 0.0)
                .map(|_| ())));
            o.push(st(cache.implant_edgeuse(0, true)));
            o.push(st(cache.implant_poly_edge(0, NodeId(0))));
            push_dom(&mut o, &cache.uv_domain());
            o.push(1.0);
            o.push(flag(
                cache.patch_boundary_bounding_planes().are_planes_computed(),
            ));
            Ok(o)
        }
        OpIn::Face => {
            let cache = cache_of(need()?, None);
            cache.face().map(|f| {
                o.push(flag(f.is_some()));
                o
            })
        }
    };
    Ok(run)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let run = rust_op(i)?;
    let is_subdiv = matches!(i.op, OpIn::Subdiv { .. });
    Ok(match run {
        Ok(o) if is_subdiv => Output::new().values("status", vec![0.0]).values("out", o),
        Ok(o) => to_output(&o),
        Err(e) => Output::unported(&e).unwrap_or_else(|| to_output(&[status(&e)])),
    })
}

// ---- input contract -----------------------------------------------------------------

/// The size bounds of the surface and curve blocks.
pub(crate) const LIMITS: Limits = Limits {
    max_index: 32,
    max_degree: 7,
    max_coord: 1e6,
};
/// The most subdivision tree nodes.
const MAX_NODES: usize = 256;
/// Object indices (faces, pointers) are below this.
const MAX_OBJECTS: i64 = 4096;

pub(crate) fn fin(v: f64) -> bool {
    contract::finite(v, LIMITS.max_coord)
}

pub(crate) fn vec3(v: &[f64; 3]) -> bool {
    contract::vec3(v, LIMITS.max_coord)
}

/// The surface block of a B-spline surface with its flags: a form up to 11 and a
/// [`contract::surface_block`].
pub(crate) fn bss_block(b: &BssIn) -> Option<contract::SurfaceBlock> {
    let s = srf(&b.srf).ok()?;
    (b.form <= 11)
        .then(|| contract::surface_block(&s.net, s.p, s.q, &s.u, &s.v, &LIMITS))
        .flatten()
}

pub(crate) fn inline_block(s: &InlineSrf) -> bool {
    contract::surface_block(&s.net, s.p, s.q, &s.u, &s.v, &LIMITS).is_some()
}

pub(crate) fn curves_ok(c: Option<&Vec<CrvIn>>) -> bool {
    c.is_none_or(|v| {
        v.len() < 9
            && v
                .iter()
                .all(|c| contract::curve_block(c.dim, &c.cpts, c.p, &c.u, &LIMITS))
    })
}

/// Alternate cache user data: a finite vector, an integer long within `2e9`, a finite
/// double and an object index in `[-1, MAX_OBJECTS)`.
pub(crate) fn key_ok(k: &KeyIn) -> bool {
    let l = k.l.unwrap_or(0);
    let p = k.p.unwrap_or(-1);
    vec3(&k.vec.unwrap_or([0.0; 3]))
        && l.unsigned_abs() <= 2_000_000_000
        && fin(k.d.unwrap_or(0.0))
        && (-1..MAX_OBJECTS).contains(&p)
}

/// Whether a face index fits a node class: only inside nodes (class 1) have a face.
fn face_ok(face: i64, class: u8) -> bool {
    (-1..MAX_OBJECTS).contains(&face) && (face < 0 || class == 1)
}

/// The node count of a subdivision tree that keeps the contract: 1 to [`MAX_NODES`] nodes
/// with links in `[-1, n)`, surface subdivision aux types (3, 4, 6), splits up to 2, classes
/// up to 3 with [`face_ok`] faces, domains inside the surface's; node 0 the root, every node
/// reached once from it through child pairs of distinct nodes that point back.
fn tree_ok(t: &[NodeIn], srf: &contract::SurfaceBlock) -> Option<usize> {
    let n = t.len();
    if n == 0 || n > MAX_NODES {
        return None;
    }
    let link = |l: i64| (-1..n as i64).contains(&l);
    let nodes_ok = t.iter().all(|k| {
        link(k.parent)
            && link(k.c1)
            && link(k.c2)
            && matches!(k.aux, 3 | 4 | 6)
            && k.split <= 2
            && k.class <= 3
            && face_ok(k.face, k.class)
            && contract::domain_in(&k.dom, &srf.dom, false, LIMITS.max_coord)
    });
    if !nodes_ok || t.first()?.parent != -1 {
        return None;
    }
    let mut seen = vec![false; n];
    let mut stack = vec![0usize];
    while let Some(k) = stack.pop() {
        let s = seen.get_mut(k)?;
        if *s {
            return None;
        }
        *s = true;
        let node = t.get(k)?;
        match (node.c1, node.c2) {
            (-1, -1) => {}
            (a, b) if a >= 0 && b >= 0 && a != b => {
                for c in [a as usize, b as usize] {
                    if t.get(c)?.parent != k as i64 {
                        return None;
                    }
                    stack.push(c);
                }
            }
            _ => return None,
        }
    }
    seen.iter().all(|&s| s).then_some(n)
}

/// Whether a case keeps the input contract ported from the reference's wrapper: finite
/// values, non-negative tolerances and at most 64 culled values; otherwise a surface
/// ([`bss_block`]) and the op's parameters: domains inside the surface's (of non-degenerate
/// sides where upstream divides by them), a boundary index up to 3, a [`inline_block`]
/// Bezier patch, up to 5 alternate caches and 16 queries of types up to 1 with finite
/// tolerances, [`key_ok`] keys and up to 8 [`contract::curve_block`] curves per array, a 1
/// to 16 by 1 to 16 grid of finite boxes and domains, [`tree_ok`] trees with up to 64
/// program steps (or 16 polar nodes) on nodes in range, continuity lists no longer than the
/// distinct knots with codes up to 13, and up to 6 iso calls.
fn keeps_contract(i: &Inputs) -> bool {
    let max = LIMITS.max_coord;
    match &i.op {
        OpIn::Plane3 { p, tol } => p.iter().all(vec3) && fin(*tol) && *tol >= 0.0,
        OpIn::Cull { v } => v.len() <= 64 && v.iter().all(|&x| fin(x)),
        op => {
            let Some(s) = i.srf.as_ref().and_then(bss_block) else {
                return false;
            };
            let d = &s.dom;
            match op {
                OpIn::Plane3 { .. } | OpIn::Cull { .. } | OpIn::Face => true,
                OpIn::Halfspace { base, normal } => vec3(base) && vec3(normal),
                OpIn::BPlanes { dom, index } => contract::domain_in(dom, d, false, max) && *index <= 3,
                OpIn::BezApprox { dom } | OpIn::SizeSurf { dom } => {
                    contract::domain_in(dom, d, true, max)
                }
                OpIn::SizeCorners { c } => c.iter().all(vec3),
                OpIn::Corners { dom, bez } => {
                    contract::domain_in(dom, d, false, max) && bez.as_ref().is_none_or(inline_block)
                }
                OpIn::Alt { alts, queries } => {
                    alts.len() <= 5
                        && alts.iter().all(|a| {
                            a.ty <= 1
                                && fin(a.approx)
                                && fin(a.angle)
                                && key_ok(&a.key)
                                && curves_ok(a.c3.as_ref())
                                && curves_ok(a.cuv.as_ref())
                        })
                        && queries.len() <= 16
                        && queries
                            .iter()
                            .all(|q| q.ty <= 1 && fin(q.approx) && fin(q.angle) && key_ok(&q.key))
                }
                OpIn::TreeTop { nu, nv, nodes } => {
                    (1..=16).contains(nu)
                        && (1..=16).contains(nv)
                        && nodes.len() == nu * nv
                        && nodes.iter().all(|n| {
                            vec3(&n.bbox[0]) && vec3(&n.bbox[1]) && contract::domain(&n.dom, max)
                        })
                }
                OpIn::Subdiv { tree, prog } => {
                    let Some(n) = tree_ok(tree, &s) else {
                        return false;
                    };
                    prog.len() <= 64
                        && prog.iter().all(|p| match p {
                            ProgIn::Find { class, stack } => {
                                *class <= 3 && stack.len() <= 2 * n && stack.iter().all(|&k| k < n)
                            }
                            ProgIn::Region { node } | ProgIn::FirstPatch { node } => *node < n,
                            ProgIn::Set {
                                node, class, face, ..
                            } => *node < n && *class <= 3 && face_ok(*face, *class),
                            ProgIn::Mark | ProgIn::Dump => true,
                        })
                }
                OpIn::Cont { u, v, dom } => {
                    u.len() <= s.u_distinct
                        && v.len() <= s.v_distinct
                        && u.iter().chain(v).all(|&c| c <= 13)
                        && contract::domain(dom, max)
                }
                OpIn::Iso { cache, calls } => {
                    contract::domain_in(cache, d, true, max)
                        && calls.len() <= 6
                        && calls.iter().all(|(c, tol)| {
                            contract::domain_in(c, d, true, max) && fin(*tol) && *tol >= 0.0
                        })
                }
                OpIn::Polar { tree, nodes } => tree_ok(tree, &s)
                    .is_some_and(|n| nodes.len() <= 16 && nodes.iter().all(|&k| k < n)),
                OpIn::Misc { dom, uv, .. } => {
                    contract::domain(dom, max) && uv.iter().all(|&c| fin(c))
                }
            }
        }
    }
}

// ---- generated cases ----------------------------------------------------------------

pub(crate) fn gen_knots(rng: &mut Rng, p: usize, n: usize) -> Vec<f64> {
    let interior = n - p;
    let mut inner: Vec<f64> = (0..interior).map(|_| rng.uniform(0.05, 0.95)).collect();
    if rng.chance(0.2) && interior >= 2 {
        if let Some(&a) = inner.first() {
            if let Some(b) = inner.get_mut(1) {
                *b = a;
            }
        }
    }
    inner.sort_by(f64::total_cmp);
    let (a, b) = if rng.chance(0.5) {
        (0.0, 1.0)
    } else {
        let a = rng.uniform(-2.0, 2.0);
        (a, a + rng.uniform(0.5, 3.0))
    };
    let mut k = vec![a; p + 1];
    k.extend(inner.iter().map(|t| a + t * (b - a)));
    k.extend(vec![b; p + 1]);
    k
}

/// A surface: a bumpy grid, a plane, a cylinder-like sheet, or one with a collapsed
/// (degenerate) side.
pub(crate) fn gen_srf(rng: &mut Rng, max_deg: usize) -> InlineSrf {
    let p = 1 + rng.below(max_deg as u64) as usize;
    let q = 1 + rng.below(max_deg as u64) as usize;
    let n = p + rng.below(3) as usize;
    let m = q + rng.below(3) as usize;
    let kind = rng.below(5);
    let amp = if kind == 1 {
        0.0
    } else {
        rng.uniform(0.0, 1.0)
    };
    let rational = rng.chance(0.15);
    let net = (0..=n)
        .map(|i| {
            (0..=m)
                .map(|j| {
                    let (mut x, mut y, mut z) = (
                        i as f64 + rng.uniform(-0.2, 0.2),
                        j as f64 + rng.uniform(-0.2, 0.2),
                        amp * rng.uniform(-1.0, 1.0),
                    );
                    match kind {
                        // planar
                        1 => z = 0.0,
                        // cylinder-like: v straight lines, u bent
                        2 => {
                            let t = i as f64 / n as f64 * 2.5;
                            x = det::cos(t) * 3.0;
                            z = det::sin(t) * 3.0;
                            y = j as f64;
                        }
                        // u = 0 side collapsed to a point
                        3 if i == 0 => {
                            x = 0.0;
                            y = 0.0;
                            z = 0.0;
                        }
                        _ => {}
                    }
                    if rational {
                        let w = rng.uniform(0.5, 2.0);
                        [x * w, y * w, z * w, w]
                    } else {
                        [x, y, z, NOW]
                    }
                })
                .collect()
        })
        .collect();
    InlineSrf {
        net,
        p,
        q,
        u: gen_knots(rng, p, n),
        v: gen_knots(rng, q, m),
    }
}

pub(crate) fn gen_bss(rng: &mut Rng, s: InlineSrf) -> BssIn {
    BssIn {
        oob: rng.chance(0.1),
        form: if rng.chance(0.85) {
            11
        } else {
            rng.below(10) as u8
        },
        srf: SrfIn::Inline(s),
    }
}

pub(crate) fn gen_curve(rng: &mut Rng) -> CrvIn {
    let p = 1 + rng.below(3) as usize;
    let n = p + rng.below(3) as usize;
    let cpts = (0..=n)
        .map(|i| {
            [
                i as f64,
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                NOW,
            ]
        })
        .collect();
    CrvIn {
        dim: 3,
        cpts,
        p,
        u: gen_knots(rng, p, n),
    }
}

pub(crate) fn domain_of_srf(s: &InlineSrf) -> [f64; 4] {
    let u0 = s.u.first().copied().unwrap_or(0.0);
    let u1 = s.u.last().copied().unwrap_or(1.0);
    let v0 = s.v.first().copied().unwrap_or(0.0);
    let v1 = s.v.last().copied().unwrap_or(1.0);
    [u0, v0, u1, v1]
}

/// A sub-domain of `d`: the whole, a knot-aligned or a random piece.
pub(crate) fn gen_sub_dom(rng: &mut Rng, d: [f64; 4]) -> [f64; 4] {
    if rng.chance(0.3) {
        return d;
    }
    let mut pick = |a: f64, b: f64| {
        let s = rng.uniform(0.0, 0.6);
        let e = rng.uniform(s + 0.2, 1.0);
        (a + s * (b - a), a + e * (b - a))
    };
    let (a, b) = pick(d[0], d[2]);
    let (c, e) = pick(d[1], d[3]);
    [a, c, b, e]
}

pub(crate) fn gvec(rng: &mut Rng, s: f64) -> [f64; 3] {
    [rng.uniform(-s, s), rng.uniform(-s, s), rng.uniform(-s, s)]
}

pub(crate) fn gen_key(rng: &mut Rng) -> KeyIn {
    KeyIn {
        vec: rng.chance(0.4).then(|| gvec(rng, 2.0)),
        b: rng.chance(0.4).then(|| rng.chance(0.5)),
        l: rng.chance(0.4).then(|| rng.range_i64(-2, 3)),
        d: rng.chance(0.4).then(|| rng.uniform(-1.0, 1.0)),
        p: rng.chance(0.3).then(|| rng.range_i64(0, 3)),
    }
}

/// A key equal to or slightly off `k` (or with values left out).
pub(crate) fn perturb_key(rng: &mut Rng, k: &KeyIn) -> KeyIn {
    let mut q = k.clone();
    match rng.below(6) {
        0 => {
            q.vec = q
                .vec
                .map(|v| [v[0] + rng.uniform(-1e-12, 1e-12), v[1], v[2]]);
        }
        1 => q.b = None,
        2 => q.l = q.l.map(|l| l + 1),
        3 => q.d = q.d.map(|d| d + rng.uniform(-2e-12, 2e-12)),
        4 => q.p = Some(rng.range_i64(0, 3)),
        _ => {}
    }
    q
}

/// A random subdivision tree over `dom`: binary splits of random leaves.
fn gen_tree(rng: &mut Rng, dom: [f64; 4], polar: bool) -> Vec<NodeIn> {
    let mut t = vec![NodeIn {
        parent: -1,
        c1: -1,
        c2: -1,
        aux: 3,
        split: 2,
        marked: false,
        class: 0,
        face: -1,
        dom,
    }];
    let splits = rng.below(if polar { 6 } else { 14 }) as usize;
    for _ in 0..splits {
        let leaves: Vec<usize> = t
            .iter()
            .enumerate()
            .filter(|(_, n)| n.c1 < 0)
            .map(|(k, _)| k)
            .collect();
        let Some(&l) = rng.choose(&leaves) else {
            break;
        };
        let n = t.len() as i64;
        let aux = *rng.choose(&[3u8, 3, 4, 6]).unwrap_or(&3);
        let split = u8::from(rng.chance(0.5));
        let Some(node) = t.get_mut(l) else {
            break;
        };
        let d = node.dom;
        node.c1 = n;
        node.c2 = n + 1;
        node.split = split;
        node.aux = aux;
        let f = if rng.chance(0.7) {
            0.5
        } else {
            rng.uniform(0.2, 0.8)
        };
        let (d1, d2) = if split == 0 {
            let m = d[0] + f * (d[2] - d[0]);
            ([d[0], d[1], m, d[3]], [m, d[1], d[2], d[3]])
        } else {
            let m = d[1] + f * (d[3] - d[1]);
            ([d[0], d[1], d[2], m], [d[0], m, d[2], d[3]])
        };
        for dd in [d1, d2] {
            t.push(NodeIn {
                parent: l as i64,
                c1: -1,
                c2: -1,
                aux: if rng.chance(0.8) { 3 } else { 6 },
                split: 2,
                marked: false,
                class: 0,
                face: -1,
                dom: dd,
            });
        }
    }
    // classify some leaves
    for n in &mut t {
        if n.c1 >= 0 || polar {
            continue;
        }
        let r = rng.below(10);
        let (class, marked) = match r {
            0 | 1 => (1, true),
            2 | 3 => (2, true),
            4 => (3, true),
            5 => (1, false),
            _ => (0, false),
        };
        n.class = class;
        n.marked = marked;
        if class == 1 && rng.chance(0.7) {
            n.face = rng.range_i64(0, 5);
        }
    }
    t
}

fn gen_prog(rng: &mut Rng, t: &[NodeIn]) -> Vec<ProgIn> {
    let n = t.len();
    let mut prog = Vec::new();
    for _ in 0..=rng.below(4) {
        let p = match rng.below(6) {
            0 => ProgIn::Find {
                class: rng.below(4) as u8,
                stack: if rng.chance(0.6) {
                    vec![0]
                } else {
                    (0..=rng.below(3))
                        .map(|_| rng.below(n as u64) as usize)
                        .collect()
                },
            },
            1 | 2 => ProgIn::Region {
                node: rng.below(n as u64) as usize,
            },
            3 => {
                let class = rng.below(4) as u8;
                ProgIn::Set {
                    node: rng.below(n as u64) as usize,
                    marked: rng.chance(0.5),
                    class,
                    face: if class == 1 { rng.range_i64(-1, 4) } else { -1 },
                }
            }
            4 => ProgIn::Dump,
            5 if rng.chance(0.5) => ProgIn::FirstPatch {
                node: rng.below(n as u64) as usize,
            },
            _ => ProgIn::Mark,
        };
        prog.push(p);
    }
    if rng.chance(0.6) {
        prog.push(ProgIn::Mark);
    }
    prog.push(ProgIn::Dump);
    prog
}

/// A grid of first generation nodes over `dom` with boxes from the surface's net.
fn gen_tree_top(rng: &mut Rng, dom: [f64; 4]) -> OpIn {
    let nu = 1 + rng.below(6) as usize;
    let nv = 1 + rng.below(6) as usize;
    let mut nodes = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let u0 = dom[0] + (dom[2] - dom[0]) * i as f64 / nu as f64;
            let u1 = dom[0] + (dom[2] - dom[0]) * (i + 1) as f64 / nu as f64;
            let v0 = dom[1] + (dom[3] - dom[1]) * j as f64 / nv as f64;
            let v1 = dom[1] + (dom[3] - dom[1]) * (j + 1) as f64 / nv as f64;
            let a = [
                i as f64 + rng.uniform(-0.1, 0.1),
                j as f64 * rng.uniform(0.5, 2.0),
                rng.uniform(-1.0, 0.0),
            ];
            let b = [
                a[0] + rng.uniform(0.5, 1.5),
                a[1] + rng.uniform(0.2, 2.0),
                rng.uniform(0.0, 1.0),
            ];
            nodes.push(FirstGenIn {
                bbox: [a, b],
                dom: [u0, v0, u1, v1],
            });
        }
    }
    OpIn::TreeTop { nu, nv, nodes }
}

#[allow(clippy::too_many_lines)]
fn gen_case(rng: &mut Rng) -> Inputs {
    let max_deg = if rng.chance(0.3) { 2 } else { 4 };
    let s = gen_srf(rng, max_deg);
    let d = domain_of_srf(&s);
    let b = gen_bss(rng, s.clone());
    let op = match rng.below(20) {
        0 => {
            let a = gvec(rng, 3.0);
            let p = match rng.below(4) {
                // collinear
                0 => {
                    let dir = gvec(rng, 1.0);
                    let t1 = rng.uniform(0.5, 2.0);
                    let t2 = rng.uniform(2.5, 4.0);
                    [
                        a,
                        [a[0] + t1 * dir[0], a[1] + t1 * dir[1], a[2] + t1 * dir[2]],
                        [a[0] + t2 * dir[0], a[1] + t2 * dir[1], a[2] + t2 * dir[2]],
                    ]
                }
                // short edge
                1 => [a, [a[0] + 1e-6, a[1], a[2]], gvec(rng, 3.0)],
                _ => [a, gvec(rng, 3.0), gvec(rng, 3.0)],
            };
            OpIn::Plane3 {
                p,
                tol: *rng.choose(&[0.0001, 0.0, 0.01]).unwrap_or(&0.0001),
            }
        }
        1 => OpIn::Halfspace {
            base: gvec(rng, 2.0),
            normal: if rng.chance(0.5) {
                [0.0, 0.0, if rng.chance(0.5) { 1.0 } else { -1.0 }]
            } else {
                gvec(rng, 1.0)
            },
        },
        2..=4 => OpIn::BPlanes {
            dom: gen_sub_dom(rng, d),
            index: rng.below(4) as usize,
        },
        5 => OpIn::BezApprox {
            dom: gen_sub_dom(rng, d),
        },
        6 => OpIn::SizeCorners {
            c: if rng.chance(0.15) {
                [[1.0, 1.0, 1.0]; 4]
            } else {
                [
                    gvec(rng, 3.0),
                    gvec(rng, 3.0),
                    gvec(rng, 3.0),
                    gvec(rng, 3.0),
                ]
            },
        },
        7 => OpIn::SizeSurf {
            dom: gen_sub_dom(rng, d),
        },
        8 => OpIn::Corners {
            dom: gen_sub_dom(rng, d),
            bez: rng.chance(0.5).then(|| gen_srf(rng, 3)),
        },
        9 | 10 => {
            let na = rng.below(6) as usize;
            let alts: Vec<AltIn> = (0..na)
                .map(|_| AltIn {
                    ty: rng.below(2) as u8,
                    approx: *rng.choose(&[0.01, 0.001, 0.1]).unwrap_or(&0.01),
                    angle: *rng.choose(&[0.1, 0.2]).unwrap_or(&0.1),
                    key: gen_key(rng),
                    c3: rng
                        .chance(0.7)
                        .then(|| (0..rng.below(3)).map(|_| gen_curve(rng)).collect()),
                    cuv: rng
                        .chance(0.5)
                        .then(|| (0..rng.below(3)).map(|_| gen_curve(rng)).collect()),
                })
                .collect();
            let queries = (0..=rng.below(4))
                .map(|_| {
                    let base = rng.choose(&alts).cloned();
                    match base {
                        Some(a) if rng.chance(0.7) => QueryIn {
                            ty: if rng.chance(0.9) { a.ty } else { 1 - a.ty },
                            approx: a.approx + if rng.chance(0.8) { 0.0 } else { 1e-9 },
                            angle: a.angle,
                            key: perturb_key(rng, &a.key),
                            w3: rng.chance(0.7),
                            wuv: rng.chance(0.5),
                        },
                        _ => QueryIn {
                            ty: rng.below(2) as u8,
                            approx: 0.01,
                            angle: 0.1,
                            key: gen_key(rng),
                            w3: rng.chance(0.5),
                            wuv: rng.chance(0.5),
                        },
                    }
                })
                .collect();
            OpIn::Alt { alts, queries }
        }
        11 => gen_tree_top(rng, d),
        12..=14 | 18 => {
            let sub = gen_sub_dom(rng, d);
            let tree = gen_tree(rng, sub, false);
            let prog = gen_prog(rng, &tree);
            OpIn::Subdiv { tree, prog }
        }
        15 => {
            let ud = 1 + s.u.windows(2).filter(|w| w.first() != w.last()).count();
            let vd = 1 + s.v.windows(2).filter(|w| w.first() != w.last()).count();
            let nu = rng.below(ud as u64 + 1) as usize;
            let nv = rng.below(vd as u64 + 1) as usize;
            OpIn::Cont {
                u: (0..nu).map(|_| rng.below(14) as u8).collect(),
                v: (0..nv).map(|_| rng.below(14) as u8).collect(),
                dom: gen_sub_dom(rng, d),
            }
        }
        16 => {
            let cache = gen_sub_dom(rng, d);
            let calls = (0..=rng.below(4))
                .map(|_| {
                    let dd = if rng.chance(0.6) {
                        cache
                    } else {
                        gen_sub_dom(rng, d)
                    };
                    (dd, *rng.choose(&[0.001, 0.01, 0.0005]).unwrap_or(&0.001))
                })
                .collect();
            OpIn::Iso { cache, calls }
        }
        17 => {
            let sub = gen_sub_dom(rng, d);
            let tree = gen_tree(rng, sub, true);
            let n = tree.len();
            let nodes = (0..=rng.below(4))
                .map(|_| rng.below(n as u64) as usize)
                .collect();
            OpIn::Polar { tree, nodes }
        }
        _ => match rng.below(3) {
            0 => OpIn::Cull {
                v: (0..rng.below(10)).map(|i| i as f64 * 1.5).collect(),
            },
            1 => OpIn::Face,
            _ => OpIn::Misc {
                dom: gen_sub_dom(rng, d),
                test: rng.chance(0.5),
                uv: [
                    rng.uniform(d[0] - 0.5, d[2] + 0.5),
                    rng.uniform(d[1] - 0.5, d[3] + 0.5),
                ],
            },
        },
    };
    let srf = (!matches!(op, OpIn::Plane3 { .. } | OpIn::Cull { .. })).then_some(b);
    Inputs { srf, op }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.surface_cache_p1"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        for _ in 0..64 {
            let i = gen_case(rng);
            if keeps_contract(&i) {
                return serde_json::to_value(i).ok();
            }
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
    use std::collections::BTreeMap;

    /// The generators reach the ops with successful outcomes on the Rust side (the polar
    /// boxes, the Bezier approximation and `GetFace` are always deferred until
    /// `SmSurface::EvaluateNormal`, `IsSingularity` and `GetFace` are ported).
    #[test]
    fn generated_cases_cover_ops() {
        let mut tally: BTreeMap<(String, String), usize> = BTreeMap::new();
        for seed in 0..3000u64 {
            let mut rng = Rng::new(0x5eed_0000 + seed);
            let i = gen_case(&mut rng);
            if !keeps_contract(&i) {
                continue;
            }
            let op = serde_json::to_value(&i.op).unwrap()["op"].as_str().unwrap().to_string();
            let out = rust(&i).expect("harness");
            let kind = if let Some(d) = &out.deferred {
                format!("deferred:{}", d.unit)
            } else {
                let st = out.values.get("status").and_then(|v| v.first()).copied();
                format!("status:{}", st.unwrap_or(f64::NAN))
            };
            *tally.entry((op, kind)).or_default() += 1;
        }
        for (k, v) in &tally {
            println!("{k:?}: {v}");
        }
        for op in [
            "plane3",
            "halfspace",
            "b_planes",
            "size_corners",
            "size_surf",
            "corners",
            "alt",
            "tree_top",
            "subdiv",
            "cont",
            "iso",
            "misc",
            "cull",
        ] {
            assert!(
                tally.keys().any(|(n, k)| n == op && k == "status:0"),
                "{op} never succeeds"
            );
        }
    }
}
