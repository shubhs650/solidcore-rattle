// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `query.brep`.
//!
//! Ported from upstream's public `SM_API` entry points; checked against its golden. Rust:
//! `solidcore::query::brep`.
//!
//! An `evaluate` case is an entry point (`point`, `normal` or `derivatives`), an optional
//! surface (`null` for a `NULL` surface), a parameter `uv` (entries may be `"NaN"`, `"inf"`
//! or `"-inf"`) and the values the outputs hold before the call. The Rust side produces
//! the status (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust `InvalidInput`) and
//! `P Du Dv` as the entry point leaves them: the sentinels where it does not write them
//! (upstream evaluates into locals and writes the outputs only on success).
//!
//! An `attribute` case is a decimation attribute class (`decimate_vertex`,
//! `quadric_vertex` or `quadric_edge`), its id, an optional behaviour (`null` for the
//! constructor's default) and optional data written before the copy, laid out as
//! [`set_data`] reads it. The Rust side produces `id behavior type data` of the constructed
//! attribute, then of its `MakeCopy` (the quadric edge's sort index NaN while unset).
//!
//! A `box` case is a B-rep (unit `topology.edgeuse_p1`'s B-rep block, as in the
//! `query.face_p1` runner: built with the Rust kernel, or read from an `.smb` file with
//! the Rust reader, in upstream's traversal order, `query_face_p1::own_model`) and up to
//! [`MAX_BOX_STEPS`] steps run on it in order: `box` (the arguments of
//! `CalculateBoundingBox`, or its defaults), `tight`, `lock` and `unlock`. The Rust side
//! produces every step's status and box (seeded, so what a failing call leaves is
//! recorded).
//!
//! A `classify` case is such a B-rep, a point (a vertex's point, a face surface point at
//! fractions of the face's UV domain, or given coordinates; plus an offset,
//! computed on the build), a tolerance and `do_bnd`. The Rust side produces the
//! status of `SmBrep::Point3DClassify` and the classification (class, object kind and
//! index, gap, source tolerance, pre-snap parameter, curve and surface parameters,
//! parameters-set flag, face kind and index); on failure the classification as the
//! call starts it. The Rust side builds the B-rep cache with
//! `topology::brep_cache::make_brep_cache` over its build's arena identities (the
//! geometry owners the build gave, none added).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::tol::zone_tol3d;
use solidcore::intersect::point_class::{PointClassType, PointClassification};
use solidcore::kernel::Kernel;
use solidcore::topology::{Brep, BrepId, FaceId, VertexId};
use solidcore::{EntityRef, SolidError};

use solidcore::geom::attribute::{Attribute, AttributeValue, Behavior};
use solidcore::math::{Point2, Vec3};
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::query::brep::{self as qb, PolyVertexClass};
use solidcore::surface::surface::Surface;

use super::query_face_p1::{gen_face_brep, own_model, Model, NoGeometry};
use super::surface_surface_cache_p1::{harness, srf, BssIn};
use super::surface_surface_cache_p3::{gen_surf, surf_domain, surface_in, SurfIn};
use super::surface_surface_p7::{st, Fail};
use super::topology_edgeuse_p1::{gen_brep, BrepIn};
use crate::case::CaseContext;
use crate::cases::contract;
use crate::runner::default_cases;
use crate::util::flag;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Largest number of box steps a case runs.
const MAX_BOX_STEPS: usize = 8;

/// The box every box step starts from, `min max` (no box computation gives it).
const SEED_BOX: [f64; 6] = [-17.0, -19.0, -23.0, 29.0, 31.0, 37.0];

/// The classification values of a `classify` output (after the status).
const CLASSIFICATION_LEN: usize = 12;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `query.brep` runner.
pub struct Runner;

/// `SM_SUCCESS` as an output status.
const SUCCESS: f64 = 0.0;
/// The output of a case whose selected entity kind the B-rep does not have.
const NO_ENTITY: f64 = -2.0;
/// Where `P`, `Du` and `Dv` start in an evaluation output (after the status).
const P_AT: usize = 0;
const DU_AT: usize = 3;
const DV_AT: usize = 6;

/// The object kinds of a classification output (as the shim's `put_object`) and the index
/// of no object.
mod object_kind {
    pub const NONE: f64 = 0.0;
    pub const FACE: f64 = 1.0;
    pub const EDGE: f64 = 2.0;
    pub const VERTEX: f64 = 3.0;
    pub const REGION: f64 = 4.0;
    pub const OTHER: f64 = -3.0;
    pub const NO_INDEX: f64 = -1.0;
}

// ---- inputs -----------------------------------------------------------------------

/// The evaluation entry point of an `evaluate` case.
#[derive(Debug, Clone, Copy)]
enum What {
    Point,
    Normal,
    Derivatives,
}

impl ::serde::Serialize for What {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            What::Point => __serializer.serialize_unit_variant("What", 0, "point"),
            What::Normal => __serializer.serialize_unit_variant("What", 1, "normal"),
            What::Derivatives => __serializer.serialize_unit_variant("What", 2, "derivatives"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for What {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["point", "normal", "derivatives"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "point" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(What::Point)
            }
            "normal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(What::Normal)
            }
            "derivatives" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(What::Derivatives)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An `evaluate` case.
#[derive(Debug, Clone)]
struct EvalIn {
    what: What,
    surf: Option<SurfIn>,
    uv: [f64; 2],
    /// `P Du Dv` before the call.
    sentinel: [f64; 9],
}

impl ::serde::Serialize for EvalIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EvalIn", 4)?;
        __state.serialize_field("what", &self.what)?;
        __state.serialize_field("surf", &self.surf)?;
        {
            struct __With<'a>(&'a [f64; 2]);
            impl ::serde::Serialize for __With<'_> {
                fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                    non_finite2::serialize(self.0, __serializer)
                }
            }
            __state.serialize_field("uv", &__With(&self.uv))?;
        }
        __state.serialize_field("sentinel", &self.sentinel)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EvalIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["what", "surf", "uv", "sentinel"];
        let mut what = None;
        let mut surf = None;
        let mut uv = None;
        let mut sentinel = None;
        for __entry in ::serde::de::fields(__content, "struct EvalIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "what" => ::serde::de::set(&mut what, "what", __value)?,
                "surf" => ::serde::de::set(&mut surf, "surf", __value)?,
                "uv" => ::serde::de::set_with(&mut uv, "uv", __value, |it| non_finite2::deserialize(it))?,
                "sentinel" => ::serde::de::set(&mut sentinel, "sentinel", __value)?,
                _ => {}
            }
        }
        Ok(EvalIn {
            what: ::serde::de::required(what, "what")?,
            surf: ::serde::de::required(surf, "surf")?,
            uv: uv.ok_or_else(|| ::serde::de::missing_field("uv"))?,
            sentinel: ::serde::de::required(sentinel, "sentinel")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["what", "surf", "uv", "sentinel"]))
    }
}

/// The class of an `attribute` case.
#[derive(Debug, Clone, Copy)]
enum Kind {
    DecimateVertex,
    QuadricVertex,
    QuadricEdge,
}

impl ::serde::Serialize for Kind {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Kind::DecimateVertex => __serializer.serialize_unit_variant("Kind", 0, "decimate_vertex"),
            Kind::QuadricVertex => __serializer.serialize_unit_variant("Kind", 1, "quadric_vertex"),
            Kind::QuadricEdge => __serializer.serialize_unit_variant("Kind", 2, "quadric_edge"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Kind {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["decimate_vertex", "quadric_vertex", "quadric_edge"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "decimate_vertex" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Kind::DecimateVertex)
            }
            "quadric_vertex" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Kind::QuadricVertex)
            }
            "quadric_edge" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Kind::QuadricEdge)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An `attribute` case.
#[derive(Debug, Clone)]
struct AttrIn {
    kind: Kind,
    id: u64,
    behavior: Option<u8>,
    /// The data written before the copy (without the sort index):
    /// `class distance error N`, `Q0 Q1 Q2 b c` or `P error`.
    data: Option<Vec<f64>>,
    /// The sort index written with the data (decimate vertex and quadric edge).
    sort: Option<u64>,
}

impl ::serde::Serialize for AttrIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("AttrIn", 5)?;
        __state.serialize_field("kind", &self.kind)?;
        __state.serialize_field("id", &self.id)?;
        __state.serialize_field("behavior", &self.behavior)?;
        __state.serialize_field("data", &self.data)?;
        __state.serialize_field("sort", &self.sort)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for AttrIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["kind", "id", "behavior", "data", "sort"];
        let mut kind = None;
        let mut id = None;
        let mut behavior = None;
        let mut data = None;
        let mut sort = None;
        for __entry in ::serde::de::fields(__content, "struct AttrIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                "id" => ::serde::de::set(&mut id, "id", __value)?,
                "behavior" => ::serde::de::set(&mut behavior, "behavior", __value)?,
                "data" => ::serde::de::set(&mut data, "data", __value)?,
                "sort" => ::serde::de::set(&mut sort, "sort", __value)?,
                _ => {}
            }
        }
        Ok(AttrIn {
            kind: ::serde::de::required(kind, "kind")?,
            id: ::serde::de::required(id, "id")?,
            behavior: ::serde::de::required(behavior, "behavior")?,
            data: ::serde::de::required(data, "data")?,
            sort: sort.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["kind", "id", "behavior", "data", "sort"]))
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Evaluate(EvalIn),
    Attribute(AttrIn),
    Box(BoxIn),
    Classify(ClassifyIn),
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Evaluate(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "Inputs", "Evaluate", "op", "evaluate", __field0),
            Inputs::Attribute(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "Inputs", "Attribute", "op", "attribute", __field0),
            Inputs::Box(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "Inputs", "Box", "op", "box", __field0),
            Inputs::Classify(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "Inputs", "Classify", "op", "classify", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["evaluate", "attribute", "box", "classify"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "evaluate" => {
                Ok(Inputs::Evaluate(::serde::Deserialize::from_content(__content)?))
            }
            "attribute" => {
                Ok(Inputs::Attribute(::serde::Deserialize::from_content(__content)?))
            }
            "box" => {
                Ok(Inputs::Box(::serde::Deserialize::from_content(__content)?))
            }
            "classify" => {
                Ok(Inputs::Classify(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Where the point of a `classify` case is.
#[derive(Debug, Clone)]
enum At {
    /// The point of vertex `index` (modulo the vertex count).
    Vertex { index: usize },
    /// The surface point of face `index` (modulo the face count) at fractions `u`, `v`
    /// of its UV domain.
    Face { index: usize, u: f64, v: f64 },
    /// Given coordinates.
    Point { p: [f64; 3] },
}

impl ::serde::Serialize for At {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            At::Vertex { index } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("At", 2)?;
                __state.serialize_field("at", &"vertex")?;
                __state.serialize_field("index", index)?;
                __state.end()
            }
            At::Face { index, u, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("At", 4)?;
                __state.serialize_field("at", &"face")?;
                __state.serialize_field("index", index)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            At::Point { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("At", 2)?;
                __state.serialize_field("at", &"point")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for At {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["vertex", "face", "point"];
        let (__variant, __content) = ::serde::de::tagged(__content, "at", "internally tagged enum At", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "vertex" => {
                const __FIELDS: &[&str] = &["index"];
                let mut index = None;
                for __entry in ::serde::de::fields(__content, "struct variant At::Vertex", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        _ => {}
                    }
                }
                Ok(At::Vertex {
                    index: ::serde::de::required(index, "index")?,
                })
            }
            "face" => {
                const __FIELDS: &[&str] = &["index", "u", "v"];
                let mut index = None;
                let mut u = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant At::Face", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(At::Face {
                    index: ::serde::de::required(index, "index")?,
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "point" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant At::Point", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(At::Point {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// A `classify` case.
#[derive(Debug, Clone)]
struct ClassifyIn {
    brep: Value,
    at: At,
    offset: [f64; 3],
    tol: f64,
    do_bnd: bool,
}

impl ::serde::Serialize for ClassifyIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeMap as _;
        let mut __state = __serializer.serialize_map(None)?;
        __state.serialize_entry(&"brep", &self.brep)?;
        {
            ::serde::Serialize::serialize(&self.at, ::serde::__private::FlatSerializer(&mut __state))?;
        }
        __state.serialize_entry(&"offset", &self.offset)?;
        __state.serialize_entry(&"tol", &self.tol)?;
        __state.serialize_entry(&"do_bnd", &self.do_bnd)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ClassifyIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "offset", "tol", "do_bnd"];
        let mut brep = None;
        let mut offset = None;
        let mut tol = None;
        let mut do_bnd = None;
        let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
        for __entry in ::serde::de::fields(__content, "struct ClassifyIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "offset" => ::serde::de::set(&mut offset, "offset", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "do_bnd" => ::serde::de::set(&mut do_bnd, "do_bnd", __value)?,
                _ => __rest.push((__key, __value.held())),
            }
        }
        let at = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
        Ok(ClassifyIn {
            brep: ::serde::de::required(brep, "brep")?,
            at,
            offset: offset.unwrap_or_default(),
            tol: ::serde::de::required(tol, "tol")?,
            do_bnd: ::serde::de::required(do_bnd, "do_bnd")?,
        })
    }
}

/// A step of a `box` case.
#[derive(Debug, Clone, Copy)]
enum StepIn {
    Box {
        approx: bool,
        tight: bool,
        expand: bool,
        defaults: bool,
    },
    Tight,
    Lock {
        tight: bool,
        defaults: bool,
    },
    Unlock,
}

impl ::serde::Serialize for StepIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            StepIn::Box { approx, tight, expand, defaults } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("StepIn", 5)?;
                __state.serialize_field("step", &"box")?;
                __state.serialize_field("approx", approx)?;
                __state.serialize_field("tight", tight)?;
                __state.serialize_field("expand", expand)?;
                __state.serialize_field("defaults", defaults)?;
                __state.end()
            }
            StepIn::Tight => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("StepIn", 1)?;
                __state.serialize_field("step", &"tight")?;
                __state.end()
            }
            StepIn::Lock { tight, defaults } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("StepIn", 3)?;
                __state.serialize_field("step", &"lock")?;
                __state.serialize_field("tight", tight)?;
                __state.serialize_field("defaults", defaults)?;
                __state.end()
            }
            StepIn::Unlock => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("StepIn", 1)?;
                __state.serialize_field("step", &"unlock")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for StepIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["box", "tight", "lock", "unlock"];
        let (__variant, __content) = ::serde::de::tagged(__content, "step", "internally tagged enum StepIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "box" => {
                const __FIELDS: &[&str] = &["approx", "tight", "expand", "defaults"];
                let mut approx = None;
                let mut tight = None;
                let mut expand = None;
                let mut defaults = None;
                for __entry in ::serde::de::fields(__content, "struct variant StepIn::Box", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "approx" => ::serde::de::set(&mut approx, "approx", __value)?,
                        "tight" => ::serde::de::set(&mut tight, "tight", __value)?,
                        "expand" => ::serde::de::set(&mut expand, "expand", __value)?,
                        "defaults" => ::serde::de::set(&mut defaults, "defaults", __value)?,
                        _ => {}
                    }
                }
                Ok(StepIn::Box {
                    approx: ::serde::de::required(approx, "approx")?,
                    tight: ::serde::de::required(tight, "tight")?,
                    expand: ::serde::de::required(expand, "expand")?,
                    defaults: defaults.unwrap_or_default(),
                })
            }
            "tight" => Ok(StepIn::Tight),
            "lock" => {
                const __FIELDS: &[&str] = &["tight", "defaults"];
                let mut tight = None;
                let mut defaults = None;
                for __entry in ::serde::de::fields(__content, "struct variant StepIn::Lock", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tight" => ::serde::de::set(&mut tight, "tight", __value)?,
                        "defaults" => ::serde::de::set(&mut defaults, "defaults", __value)?,
                        _ => {}
                    }
                }
                Ok(StepIn::Lock {
                    tight: ::serde::de::required(tight, "tight")?,
                    defaults: defaults.unwrap_or_default(),
                })
            }
            "unlock" => Ok(StepIn::Unlock),
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// A `box` case.
#[derive(Debug, Clone)]
struct BoxIn {
    brep: Value,
    steps: Vec<StepIn>,
}

impl ::serde::Serialize for BoxIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BoxIn", 2)?;
        __state.serialize_field("brep", &self.brep)?;
        __state.serialize_field("steps", &self.steps)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BoxIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "steps"];
        let mut brep = None;
        let mut steps = None;
        for __entry in ::serde::de::fields(__content, "struct BoxIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "steps" => ::serde::de::set(&mut steps, "steps", __value)?,
                _ => {}
            }
        }
        Ok(BoxIn {
            brep: ::serde::de::required(brep, "brep")?,
            steps: ::serde::de::required(steps, "steps")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["brep", "steps"]))
    }
}

/// A `[f64; 2]` whose entries may be `"NaN"`, `"inf"` or `"-inf"` (JSON has no
/// non-finite numbers).
mod non_finite2 {
    use serde::de::Error;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    use serde_json::Value;

    use crate::json::num;

    pub fn serialize<S: Serializer>(v: &[f64; 2], s: S) -> Result<S::Ok, S::Error> {
        v.map(num).serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<[f64; 2], D::Error> {
        let float = |v: &Value| match v {
            Value::Number(n) => n
                .as_f64()
                .ok_or_else(|| D::Error::custom(format!("bad number {n}"))),
            Value::String(s) if s == "NaN" => Ok(f64::NAN),
            Value::String(s) if s == "inf" => Ok(f64::INFINITY),
            Value::String(s) if s == "-inf" => Ok(f64::NEG_INFINITY),
            other => Err(D::Error::custom(format!("bad float {other}"))),
        };
        let [a, b] = <[Value; 2]>::deserialize(d)?;
        Ok([float(&a)?, float(&b)?])
    }
}

fn eval_output(flat: &[f64]) -> Output {
    let (status, rest) = flat
        .split_first()
        .map_or((f64::NAN, &[][..]), |(s, r)| (*s, r));
    Output::new()
        .values("status", vec![status])
        .values("p_du_dv", rest.to_vec())
}

/// An `ULONG` as its exact 32-bit halves `hi lo`.
fn halves(v: u64) -> [f64; 2] {
    [(v >> 32) as f64, (v & 0xffff_ffff) as f64]
}

/// The classified point of a `classify` case on a side's B-rep; `None` when the selected
/// kind has no entity.
fn classify_point(m: &Model, i: &ClassifyIn) -> Result<Option<[f64; 3]>, HarnessError> {
    let b = &m.brep;
    let p = match &i.at {
        At::Vertex { index } => {
            let n = b.vertices().len();
            if n == 0 {
                return Ok(None);
            }
            let v = VertexId::from_index((index % n) as u32);
            b.vertex(v).map_err(|e| harness(e.to_string()))?.point
        }
        At::Face { index, u, v } => {
            let n = b.faces().len();
            if n == 0 {
                return Ok(None);
            }
            let f = b
                .face(FaceId::from_index((index % n) as u32))
                .map_err(|e| harness(e.to_string()))?;
            let (lo, size) = (f.uv_domain.min(), f.uv_domain.size());
            let uv = Point2::new(lo.x + u * size.x, lo.y + v * size.y);
            f.surface
                .as_ref()
                .ok_or_else(|| harness("face without surface"))?
                .evaluate_point(&crate::runner_kernel(), uv)
                .map_err(|e| harness(format!("surface point: {e}")))?
        }
        At::Point { p } => Vec3::new(p[0], p[1], p[2]),
    };
    let [dx, dy, dz] = i.offset;
    Ok(Some([p.x + dx, p.y + dy, p.z + dz]))
}

// ---- Rust side ----------------------------------------------------------------------

fn rust_evaluate(i: &EvalIn) -> Result<Output, Fail> {
    let surface: Option<Surface> = i.surf.as_ref().map(surface_in).transpose()?;
    let uv = Point2::new(i.uv[0], i.uv[1]);
    let k = crate::runner_kernel();
    let mut out = i.sentinel.to_vec();
    let mut put = |at: usize, v: Vec3| {
        if let Some(slot) = out.get_mut(at..at + 3) {
            slot.copy_from_slice(&[v.x, v.y, v.z]);
        }
    };
    let code = match i.what {
        What::Point => {
            st(qb::evaluate_surface_point(&k, surface.as_ref(), uv))?.map(|p| put(P_AT, p))
        }
        What::Normal => {
            st(qb::evaluate_surface_normal(&k, surface.as_ref(), uv))?.map(|n| put(P_AT, n))
        }
        What::Derivatives => {
            st(qb::evaluate_surface_derivatives(&k, surface.as_ref(), uv))?.map(|(p, du, dv)| {
                put(P_AT, p);
                put(DU_AT, du);
                put(DV_AT, dv);
            })
        }
    }
    .map_or_else(|code| code, |()| SUCCESS);
    let mut flat = vec![code];
    flat.extend(out);
    Ok(eval_output(&flat))
}

/// Reads the `at`th entry of a data record.
fn datum(d: &[f64], at: usize) -> Result<f64, HarnessError> {
    d.get(at)
        .copied()
        .ok_or_else(|| harness("attribute data too short"))
}

fn vec_at(d: &[f64], at: usize) -> Result<Vec3, HarnessError> {
    Ok(Vec3::new(
        datum(d, at)?,
        datum(d, at + 1)?,
        datum(d, at + 2)?,
    ))
}

/// Writes a data record and sort index into the attribute (as the shim's `set_data`).
fn set_data(a: &mut Attribute, d: &[f64], sort: Option<u64>) -> Result<(), HarnessError> {
    match a.value_mut() {
        AttributeValue::DecimateVertex(v) => {
            let class = datum(d, 0)?;
            v.vertex_class = PolyVertexClass::ALL
                .get(class as usize)
                .copied()
                .ok_or_else(|| harness(format!("bad vertex class {class}")))?;
            v.vertex_distance = datum(d, 1)?;
            v.max_face_error = datum(d, 2)?;
            v.average_plane_normal = vec_at(d, 3)?;
            if let Some(s) = sort {
                v.sort_index = s;
            }
        }
        AttributeValue::QuadricVertex(v) => {
            v.q = [vec_at(d, 0)?, vec_at(d, 3)?, vec_at(d, 6)?];
            v.b = vec_at(d, 9)?;
            v.c = datum(d, 12)?;
        }
        AttributeValue::QuadricEdge(v) => {
            v.new_point = vec_at(d, 0)?;
            v.error = datum(d, 3)?;
            if sort.is_some() {
                v.sort_index = sort;
            }
        }
        _ => return Err(harness("not a decimation attribute")),
    }
    Ok(())
}

fn push_attribute(o: &mut Vec<f64>, a: &Attribute) -> Result<(), HarnessError> {
    let pv = |o: &mut Vec<f64>, v: Vec3| o.extend([v.x, v.y, v.z]);
    o.extend(halves(a.attribute_id()));
    o.extend([f64::from(a.behavior().code()), a.type_code() as f64]);
    match a.value() {
        AttributeValue::DecimateVertex(v) => {
            o.extend(halves(v.sort_index));
            o.extend([
                f64::from(v.vertex_class as u8),
                v.vertex_distance,
                v.max_face_error,
            ]);
            pv(o, v.average_plane_normal);
        }
        AttributeValue::QuadricVertex(v) => {
            for r in v.q {
                pv(o, r);
            }
            pv(o, v.b);
            o.push(v.c);
        }
        AttributeValue::QuadricEdge(v) => {
            pv(o, v.new_point);
            o.push(v.error);
            o.extend(v.sort_index.map_or([f64::NAN; 2], halves));
        }
        _ => return Err(harness("not a decimation attribute")),
    }
    Ok(())
}

fn rust_attribute(i: &AttrIn) -> Result<Output, HarnessError> {
    let behavior = match i.behavior {
        Some(b) => Behavior::from_code(i32::from(b)).map_err(|e| harness(e.to_string()))?,
        // the constructors' default argument
        None => Behavior::Copy,
    };
    let mut a = match i.kind {
        Kind::DecimateVertex => qb::decimate_vertex_attribute(i.id, behavior),
        Kind::QuadricVertex => qb::quadric_vertex_attribute(i.id, behavior),
        Kind::QuadricEdge => qb::quadric_edge_attribute(i.id, behavior),
    };
    if let Some(d) = &i.data {
        set_data(&mut a, d, i.sort)?;
    }
    let c = a.make_copy();
    let mut o = Vec::new();
    push_attribute(&mut o, &a)?;
    push_attribute(&mut o, &c)?;
    Ok(Output::new().values("attributes", o))
}

/// The sentinel box the shim seeds every box with.
fn seed_box() -> Extent3d {
    let [x0, y0, z0, x1, y1, z1] = SEED_BOX;
    Extent3d::from_points(Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1))
}

/// The `SmStatus` of a Rust result; `None` for an error upstream has no status for.
fn status_code(e: &SolidError) -> Option<f64> {
    solidcore::error::upstream_status(e).map(f64::from)
}

/// Appends a box step's status and box (the seed when it failed).
fn push_box(o: &mut Vec<f64>, r: solidcore::Result<Extent3d>) -> Result<(), Fail> {
    let (status, bx) = match r {
        Ok(bx) => (SUCCESS, bx),
        Err(e) => match Output::unported(&e) {
            Some(d) => return Err(Fail::Deferred(Box::new(d))),
            None => (
                status_code(&e).ok_or_else(|| harness(format!("rust error: {e}")))?,
                seed_box(),
            ),
        },
    };
    let (lo, hi) = (bx.min(), bx.max());
    o.extend([status, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]);
    Ok(())
}

fn run_steps(k: &Kernel, b: &mut Brep, steps: &[StepIn]) -> Result<Vec<f64>, Fail> {
    let mut o = Vec::new();
    for s in steps {
        match *s {
            StepIn::Box {
                approx,
                tight,
                expand,
                defaults,
            } => {
                let opts = if defaults {
                    qb::BoundingBoxOptions::default()
                } else {
                    qb::BoundingBoxOptions {
                        approx,
                        tight,
                        expand_by_zone_tol_3d: expand,
                    }
                };
                if opts.tight {
                    crate::dump::body(k, "tight", b);
                }
                push_box(&mut o, qb::calculate_bounding_box(k, &mut *b, opts))?;
            }
            StepIn::Tight => {
                // the body boxed, kept when a test captures it (`dump::capture`)
                crate::dump::body(k, "tight", b);
                push_box(&mut o, qb::calculate_tight_bounding_box(k, &mut *b))?;
            }
            StepIn::Lock { tight, defaults } => {
                // the default argument is `FALSE`
                let r = qb::lock_bounding_box(k, b, tight && !defaults);
                o.push(match st(r)? {
                    Ok(()) => SUCCESS,
                    Err(code) => code,
                });
            }
            StepIn::Unlock => {
                qb::unlock_bounding_box(b);
                o.push(SUCCESS);
            }
        }
    }
    // the boxed body, for the tolerance certificate (`certify::trim_tolerance`)
    #[cfg(test)]
    crate::certify::written(b);
    Ok(o)
}

fn rust_box(i: &BoxIn) -> Result<Output, Fail> {
    if i.steps.is_empty() || i.steps.len() > MAX_BOX_STEPS {
        return Err(Fail::Harness(harness("box steps: count")));
    }
    let mut m = match own_model(&i.brep)? {
        Ok(m) => m,
        Err(o) => return Ok(o),
    };
    let k = crate::runner_kernel();
    let flat = run_steps(&k, &mut m.brep, &i.steps)?;
    Ok(Output::new().values("steps", flat))
}

/// `class kind index gap src_tol presnap tparam u v param_set face_kind face_index` (as
/// the shim's `put_pc`).
fn pc_block(pc: &PointClassification<EntityRef>) -> Vec<f64> {
    let object = |o: Option<EntityRef>| match o {
        None => (object_kind::NONE, object_kind::NO_INDEX),
        Some(EntityRef::Face(f)) => (object_kind::FACE, f64::from(f.index())),
        Some(EntityRef::Edge(e)) => (object_kind::EDGE, f64::from(e.index())),
        Some(EntityRef::Vertex(v)) => (object_kind::VERTEX, f64::from(v.index())),
        Some(EntityRef::Region(r)) => (object_kind::REGION, f64::from(r.index())),
        Some(_) => (object_kind::OTHER, object_kind::NO_INDEX),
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

fn rust_classify(i: &ClassifyIn) -> Result<Output, Fail> {
    let m = match own_model(&i.brep)? {
        Ok(m) => m,
        Err(o) => return Ok(o),
    };
    let Some(p) = classify_point(&m, i)? else {
        return Ok(Output::new().values("classify", vec![NO_ENTITY]));
    };
    let k = crate::runner_kernel();
    let mut b = m.brep;
    let query = qb::BrepQuery::new(qb::BrepIdentity::arena(BrepId::from_index(0)));
    let tol = zone_tol3d(&k, i.tol);
    let r = query.point_3d_classify(&k, &mut b, Vec3::new(p[0], p[1], p[2]), tol, i.do_bnd);
    let (status, pc) = match r {
        Ok(pc) => (SUCCESS, pc),
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return Ok(d);
            }
            let Some(code) = status_code(&e) else {
                return Ok(Output::err(format!("rust error: {e}")));
            };
            // as the call starts the classification
            let mut pc = PointClassification::new(tol);
            pc.set_class_object(PointClassType::Unknown, None);
            (code, pc)
        }
    };
    let mut flat = vec![status];
    flat.extend(pc_block(&pc));
    debug_assert_eq!(flat.len(), 1 + CLASSIFICATION_LEN);
    Ok(Output::new().values("classify", flat))
}

// ---- generation ---------------------------------------------------------------------

/// A value for a data field: mostly moderate, sometimes zero, huge, tiny or non-finite
/// (the attributes copy whatever they hold).
fn gen_value(rng: &mut Rng) -> f64 {
    match rng.below(16) {
        0 => 0.0,
        1 => -1e300,
        2 => 1e-300,
        3 => f64::MIN_POSITIVE / 4.0,
        _ => rng.uniform(-1e3, 1e3),
    }
}

/// An `ULONG`: the ends of the range, the `f64` precision limits, or a random one.
fn gen_ulong(rng: &mut Rng) -> u64 {
    match rng.below(8) {
        0 => 0,
        1 => u64::from(u32::MAX),
        2 => (1 << 53) + 1,
        3 => u64::MAX,
        4 => rng.below(1 << 20),
        _ => (rng.below(1 << 32) << 32) | rng.below(1 << 32),
    }
}

fn gen_attr(rng: &mut Rng) -> AttrIn {
    let kind = match rng.below(3) {
        0 => Kind::DecimateVertex,
        1 => Kind::QuadricVertex,
        _ => Kind::QuadricEdge,
    };
    let id = gen_ulong(rng);
    let behavior = rng.chance(0.7).then(|| rng.below(5) as u8);
    let data = rng.chance(0.75).then(|| match kind {
        Kind::DecimateVertex => {
            let mut d = vec![rng.below(6) as f64];
            d.extend((0..5).map(|_| gen_value(rng)));
            d
        }
        Kind::QuadricVertex => (0..13).map(|_| gen_value(rng)).collect(),
        Kind::QuadricEdge => (0..4).map(|_| gen_value(rng)).collect(),
    });
    let sort = rng.chance(0.5).then(|| gen_ulong(rng));
    AttrIn {
        kind,
        id,
        behavior,
        data,
        sort,
    }
}

fn gen_what(rng: &mut Rng) -> What {
    match rng.below(3) {
        0 => What::Point,
        1 => What::Normal,
        _ => What::Derivatives,
    }
}

/// A parameter for a surface over `d`: mostly inside, else on a corner or side, just
/// outside, or non-finite.
fn gen_uv(rng: &mut Rng, d: [f64; 4]) -> [f64; 2] {
    let [u0, v0, u1, v1] = d;
    let inside = |rng: &mut Rng| [rng.uniform(u0, u1), rng.uniform(v0, v1)];
    match rng.below(12) {
        0 => [
            if rng.chance(0.5) { u0 } else { u1 },
            if rng.chance(0.5) { v0 } else { v1 },
        ],
        1 => {
            let [u, v] = inside(rng);
            if rng.chance(0.5) {
                [if rng.chance(0.5) { u0 } else { u1 }, v]
            } else {
                [u, if rng.chance(0.5) { v0 } else { v1 }]
            }
        }
        2 => {
            // just outside one bound
            let [u, v] = inside(rng);
            let du = (u1 - u0).abs().max(1.0) * 1e-9;
            let dv = (v1 - v0).abs().max(1.0) * 1e-9;
            match rng.below(4) {
                0 => [u0 - du, v],
                1 => [u1 + du, v],
                2 => [u, v0 - dv],
                _ => [u, v1 + dv],
            }
        }
        3 => {
            let bad = match rng.below(3) {
                0 => f64::NAN,
                1 => f64::INFINITY,
                _ => f64::NEG_INFINITY,
            };
            let [u, v] = inside(rng);
            if rng.chance(0.5) {
                [bad, v]
            } else {
                [u, bad]
            }
        }
        _ => inside(rng),
    }
}

fn gen_step(rng: &mut Rng) -> StepIn {
    match rng.below(10) {
        0..=4 => StepIn::Box {
            approx: rng.chance(0.3),
            tight: rng.chance(0.2),
            expand: rng.chance(0.7),
            defaults: rng.chance(0.3),
        },
        5 | 6 => StepIn::Tight,
        7 | 8 => StepIn::Lock {
            tight: rng.chance(0.3),
            defaults: rng.chance(0.3),
        },
        _ => StepIn::Unlock,
    }
}

fn gen_box(rng: &mut Rng) -> Option<Value> {
    let brep = gen_case_brep(rng);
    let n = 1 + rng.below(MAX_BOX_STEPS as u64) as usize;
    let steps = (0..n).map(|_| gen_step(rng)).collect();
    serde_json::to_value(Inputs::Box(BoxIn {
        brep: serde_json::to_value(&brep).ok()?,
        steps,
    }))
    .ok()
}

/// A closed box solid (two regions) with a random corner and size.
pub(crate) fn gen_box_solid(rng: &mut Rng) -> BrepIn {
    let size = *rng.choose(&[1e-2, 1.0, 1.0, 10.0, 1e3]).unwrap_or(&1.0);
    BrepIn::Box {
        origin: rng.point3(-10.0, 10.0),
        size: [
            size * rng.uniform(0.1, 1.0),
            size * rng.uniform(0.1, 1.0),
            size * rng.uniform(0.1, 1.0),
        ],
    }
}

/// Isolated vertices and wire line segments with their own tolerances; `large` is past
/// the approximation threshold of `SmBrep::CalculateBoundingBox` (500 vertices, 100
/// edges).
pub(crate) fn gen_points_brep(rng: &mut Rng, large: bool) -> BrepIn {
    let tol = |rng: &mut Rng| *rng.choose(&[0.0, 1e-7, 1e-5, 1e-3, 0.1]).unwrap_or(&1e-5);
    let (nv, ne) = if large {
        (300 + rng.below(250) as usize, 101 + rng.below(49) as usize)
    } else {
        (rng.below(6) as usize, 1 + rng.below(5) as usize)
    };
    let scale = *rng.choose(&[1e-3, 1.0, 10.0, 1e3]).unwrap_or(&1.0);
    let vertices = (0..nv)
        .map(|_| {
            let p = rng.point3(-scale, scale);
            [p[0], p[1], p[2], tol(rng)]
        })
        .collect();
    let lines = (0..ne)
        .map(|_| {
            let a = rng.point3(-scale, scale);
            let b = rng.point3(-scale, scale);
            [a[0], a[1], a[2], b[0], b[1], b[2], tol(rng)]
        })
        .collect();
    BrepIn::Points { vertices, lines }
}

/// A B-rep for a generated `box` or `classify` case.
fn gen_case_brep(rng: &mut Rng) -> BrepIn {
    match rng.below(12) {
        0..=4 => gen_face_brep(rng),
        5..=7 => gen_brep(rng),
        8 | 9 => gen_box_solid(rng),
        10 => gen_points_brep(rng, false),
        _ => {
            let large = rng.chance(0.5);
            gen_points_brep(rng, large)
        }
    }
}

fn gen_classify(rng: &mut Rng) -> Option<Value> {
    let brep = gen_case_brep(rng);
    let frac = |rng: &mut Rng| match rng.below(6) {
        0 => 0.0,
        1 => 1.0,
        2 => 0.5,
        _ => rng.unit(),
    };
    let at = match rng.below(3) {
        0 => At::Vertex {
            index: rng.below(64) as usize,
        },
        1 => At::Face {
            index: rng.below(64) as usize,
            u: frac(rng),
            v: frac(rng),
        },
        _ if rng.chance(0.1) => At::Point {
            p: *rng
                .choose(&[
                    [1e100, -1e100, 3e100],
                    [1e-200, -1e-200, 3e-200],
                    [1e6, -1e6, 3e6],
                ])
                .unwrap_or(&[0.0; 3]),
        },
        _ => At::Point {
            p: match &brep {
                BrepIn::Box { origin, size } => {
                    let mut p = *origin;
                    for (x, s) in p.iter_mut().zip(size) {
                        *x += s * rng.uniform(-0.5, 1.5);
                    }
                    p
                }
                _ => rng.point3(-20.0, 20.0),
            },
        },
    };
    let scale = *rng
        .choose(&[0.0, 0.0, 1e-9, 1e-7, 1e-5, 1e-3, 0.1, 5.0])
        .unwrap_or(&0.0);
    let offset = [
        rng.uniform(-1.0, 1.0) * scale,
        rng.uniform(-1.0, 1.0) * scale,
        rng.uniform(-1.0, 1.0) * scale,
    ];
    let tol = *rng
        .choose(&[
            0.0, 1e-10, 1e-8, 1e-6, 1e-4, 1e-2, 1e-6, 1e-6, -1e-12, -1.0, 100.0,
        ])
        .unwrap_or(&1e-6);
    serde_json::to_value(Inputs::Classify(ClassifyIn {
        brep: serde_json::to_value(&brep).ok()?,
        at,
        offset,
        tol,
        do_bnd: rng.chance(0.6),
    }))
    .ok()
}

fn gen_eval(rng: &mut Rng) -> Result<EvalIn, HarnessError> {
    let what = gen_what(rng);
    let mut sentinel = [0.0; 9];
    for s in &mut sentinel {
        *s = rng.uniform(-1e3, 1e3);
    }
    if rng.chance(0.03) {
        return Ok(EvalIn {
            what,
            surf: None,
            uv: [rng.unit(), rng.unit()],
            sentinel,
        });
    }
    let surf = gen_surf(rng);
    let uv = gen_uv(rng, surf_domain(&surf)?);
    Ok(EvalIn {
        what,
        surf: Some(surf),
        uv,
        sentinel,
    })
}

// ---- input contract -----------------------------------------------------------------

/// The largest control point index of a surface direction.
const MAX_INDEX: usize = 32;
/// The largest surface degree.
const MAX_DEGREE: usize = 7;
/// The largest magnitude of a coordinate, knot or scalar.
const MAX_COORD: f64 = 1e6;
/// The largest B-spline surface form code.
const MAX_FORM: u8 = 11;

fn fin(v: f64) -> bool {
    contract::finite(v, MAX_COORD)
}

/// A B-spline surface within the size bounds, of one rationality with weights in
/// `[1e-3, 1e3]`, 3D homogeneous points within range, and clamped knots within range.
fn bspline_surface(b: &BssIn) -> bool {
    let Ok(s) = srf(&b.srf) else {
        return false;
    };
    let (Some(n), Some(m)) = (
        s.net.len().checked_sub(1),
        s.net.first().and_then(|r| r.len().checked_sub(1)),
    ) else {
        return false;
    };
    let (Some(r), Some(q_)) = (s.u.len().checked_sub(1), s.v.len().checked_sub(1)) else {
        return false;
    };
    let w0 = s.net.first().and_then(|r| r.first()).map_or(NOW, |c| c[3]);
    b.form <= MAX_FORM
        && s.net.iter().all(|row| row.len() == m + 1)
        && n <= MAX_INDEX
        && m <= MAX_INDEX
        && s.p <= MAX_DEGREE
        && s.q <= MAX_DEGREE
        && r <= MAX_INDEX + MAX_DEGREE + 1
        && q_ <= MAX_INDEX + MAX_DEGREE + 1
        && (1..=n).contains(&s.p)
        && (1..=m).contains(&s.q)
        && r == n + s.p + 1
        && q_ == m + s.q + 1
        && s.net.iter().flatten().all(|&[x, y, z, w]| {
            z != NOZ
                && (w == NOW) == (w0 == NOW)
                && (w == NOW || (1e-3..=1e3).contains(&w))
                && [x, y, z].iter().all(|&c| fin(c))
        })
        && s.u.iter().chain(&s.v).all(|&k| fin(k))
        && contract::clamped(&s.u, s.p).is_some()
        && contract::clamped(&s.v, s.q).is_some()
}

/// Whether an evaluation keeps the input contract ported from the reference's wrapper: no
/// surface, or a B-spline, curve-bounded or plane surface as [`bspline_surface`] and
/// [`contract::plane`] take them.
fn keeps_contract(i: &EvalIn) -> bool {
    i.surf.as_ref().is_none_or(|s| match s {
        SurfIn::Bspline(b) | SurfIn::CurveBounded(b) => bspline_surface(b),
        SurfIn::Plane(p) => contract::plane(&p.o, &p.x, &p.y, p.scale, p.dom, MAX_COORD),
    })
}

// ---- runner -------------------------------------------------------------------------

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "query.brep"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        if rng.chance(0.2) {
            let i = gen_attr(rng);
            return serde_json::to_value(Inputs::Attribute(i)).ok();
        }
        if rng.chance(0.4) {
            return if rng.chance(0.5) {
                gen_box(rng)
            } else {
                gen_classify(rng)
            };
        }
        for _ in 0..64 {
            if let Some(i) = gen_eval(rng).ok().filter(keeps_contract) {
                return serde_json::to_value(Inputs::Evaluate(i)).ok();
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
        let r = match case.parse::<Inputs>()? {
            Inputs::Evaluate(i) => rust_evaluate(&i),
            Inputs::Attribute(i) => return rust_attribute(&i),
            Inputs::Box(i) => rust_box(&i),
            Inputs::Classify(i) => rust_classify(&i),
        };
        match r {
            Ok(o) => Ok(o),
            Err(Fail::Deferred(o)) => Ok(*o),
            Err(Fail::Harness(e)) => Err(e),
        }
    }
}
