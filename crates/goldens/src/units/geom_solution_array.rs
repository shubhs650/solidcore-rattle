// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.solution_array`: `SmSolutionEnd`, `SmSolution` queries and
//! `SmSolutionArray` editing and sorted insertion.
//!
//! Ported from upstream `source/SMLib/src/SmSolutionArray.cpp`; checked against its
//! golden. Rust: `solidcore::geom::solution_array`.
//!
//! A case is a program of ops run against one solution array. Objects are
//! codes `kind*100 + id` (`-1` = null): curve, surface, vertex, edge and face
//! objects are real upstream objects, the others stand-ins that only answer
//! `IsKindOf`. The Rust handles reach the same geometry through the
//! [`SolutionObject`] hooks: the shim's line and plane, and its vertex, edge and face
//! as records of one B-rep in the state the shim builds them ([`BareObjects`]). Paths
//! that need a poly vertex or volume's geometry or an object's zone tolerance are
//! deferred on the Rust side.
//!
//! Outputs: `ints` (indices, statuses, classifications, solution types, counts,
//! object codes, node ids) and `floats` (solution values and parameters, points,
//! intervals, tolerances). Every run has at least [`MIN_GENERATED`] generated
//! cases.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::geom::object::OBJECT_TYPE;
use solidcore::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType, SortKey,
    MAX_PARAMS, MAX_TREES,
};
use solidcore::curve::curve::p2::Curve;
use solidcore::curve::line::Line;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::tree::NodeId;
use solidcore::geom::vector2d::Point2;
use solidcore::math::{Point3, Vec3};
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::topology::edge as topo_edge;
use solidcore::topology::face::p2 as topo_face;
use solidcore::topology::vertex as topo_vertex;
use solidcore::topology::{Brep, Edge, EdgeId, Face, FaceId, Vertex, VertexId};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 800;

/// `SM_BIG_ULONG`: `AddSortedSolution`'s "rejected" index.
const BIG_ULONG: i64 = 99_999_999;

/// `SM_ERR`.
const SM_ERR: i64 = 1001;

/// `SmCurve_TYPE`.
const CURVE_TYPE: i64 = 14001;

/// `geom.solution_array` runner.
pub struct Runner;

/// An object code (`kind*100 + id`, see the shim).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Obj(i64);

impl SolutionObject for Obj {
    fn kind(&self) -> ObjectKind {
        match self.0 / 100 {
            0 => ObjectKind::Curve,
            1 => ObjectKind::Surface,
            2 => ObjectKind::Volume,
            3 => ObjectKind::Vertex,
            4 => ObjectKind::Edge,
            5 => ObjectKind::Face,
            6 => ObjectKind::PolyVertex,
            7 => ObjectKind::PolyEdge,
            8 => ObjectKind::PolyLoop,
            9 => ObjectKind::PolyFace,
            10 => ObjectKind::CPolyFace,
            11 => ObjectKind::PolyShell,
            12 => ObjectKind::PolyRegion,
            13 => ObjectKind::PolyBrep,
            _ => ObjectKind::Other,
        }
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        (self.kind() == ObjectKind::Curve).then(|| shim_line().natural_interval())
    }

    fn natural_uv_domain(&self) -> Option<Extent2d> {
        // (runner helper without a kernel in scope)
        (self.kind() == ObjectKind::Surface).then(|| shim_plane().natural_uv_domain_if_built())
    }

    fn vertex_point(&self) -> Option<Point3> {
        let b = BareObjects::new().ok()?;
        (self.kind() == ObjectKind::Vertex)
            .then(|| topo_vertex::point(&b.brep, b.vertex).ok())
            .flatten()
    }

    fn edge_curve(&self) -> Option<Self> {
        (self.kind() == ObjectKind::Edge).then_some(Obj(EDGE_CURVE))
    }

    fn edge_interval(&self) -> Option<Extent1d> {
        let b = BareObjects::new().ok()?;
        (self.kind() == ObjectKind::Edge)
            .then(|| topo_edge::interval(&b.brep, b.edge).ok())
            .flatten()
    }

    fn curve_point(&self, t: f64) -> Option<Point3> {
        (self.kind() == ObjectKind::Curve)
            .then(|| shim_line().evaluate_point(&solidcore::Kernel::default(), t).ok())
            .flatten()
    }

    fn face_surface(&self) -> Option<Self> {
        (self.kind() == ObjectKind::Face).then_some(Obj(FACE_SURFACE))
    }

    fn face_uv_domain(&self) -> Option<Extent2d> {
        let b = BareObjects::new().ok()?;
        (self.kind() == ObjectKind::Face)
            .then(|| topo_face::uv_domain(&b.brep, b.face).ok())
            .flatten()
    }

    fn surface_point(&self, u: f64, v: f64) -> Option<Point3> {
        (self.kind() == ObjectKind::Surface)
            .then(|| shim_plane()
                .evaluate_point(&solidcore::Kernel::default(), Point2::new(u, v))
                .ok())
            .flatten()
    }
}

/// The handle of the shim edges' curve (`the_line()`, a curve of its own that no object
/// code names; kind 0, an id the generator never draws).
const EDGE_CURVE: i64 = 99;
/// The handle of the shim faces' surface (`the_plane()`; kind 1, an id never drawn).
const FACE_SURFACE: i64 = 199;

/// The shim's line: `SmLine((0,0,0), (1,2,3), 3)` (every curve object and the edges'
/// curve).
fn shim_line() -> Curve {
    Curve::from(Line::from_points(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 2.0, 3.0),
        3,
    ))
}

/// The shim's plane: `SmPlane((0,0,1), (0,0,1))` (every surface object and the faces'
/// surface).
fn shim_plane() -> Surface {
    Surface::from(Plane::from_normal(
        Point3::new(0.0, 0.0, 1.0),
        Vec3::new(0.0, 0.0, 1.0),
    ))
}

/// The shim's vertex, edge and face objects as records of one B-rep, in the state the
/// shim builds them (default-constructed `SmVertex` / `SmEdge` / `SmFace` with only
/// `m_pCurve` / `m_pSurface` set, never joined to a B-rep): a vertex at the origin with
/// tolerance `0` and no vertex uses, an edge on the line with the empty interval,
/// tolerance `0` and no edge uses, a face on the plane and nothing else (its shell is a
/// placeholder no list names). All objects of a kind are alike, so one record each.
struct BareObjects {
    brep: Brep,
    vertex: VertexId,
    edge: EdgeId,
    face: FaceId,
}

impl BareObjects {
    fn new() -> Result<Self, SolidError> {
        let mut brep = Brep::default();
        let vertex = brep.add_vertex_record(Vertex::default())?;
        let edge = brep.add_edge_record(Edge {
            // never read: an edge's vertices are those of its (absent) edge uses
            vertices: [VertexId::from_index(u32::MAX); 2],
            edgeuses: Vec::new(),
            interval: Extent1d::new(),
            tolerance: 0.0,
            curve: Some(shim_line()),
        })?;
        let shell = brep.add_shell()?;
        let mut f = Face::new(shell);
        f.surface = Some(shim_plane());
        let face = brep.add_face_record(f)?;
        Ok(Self {
            brep,
            vertex,
            edge,
            face,
        })
    }
}

const VOLUME: i64 = 2;
const POLY_VERTEX: i64 = 6;

#[derive(Debug, Clone, PartialEq)]
struct Sol {
    t: i64,
    nv: i64,
    no: i64,
    sv: f64,
    sp: [f64; MAX_PARAMS],
    ev: f64,
    ep: [f64; MAX_PARAMS],
    objs: [i64; MAX_TREES],
    nodes: [i64; MAX_TREES],
}

impl ::serde::Serialize for Sol {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Sol", 9)?;
        __state.serialize_field("t", &self.t)?;
        __state.serialize_field("nv", &self.nv)?;
        __state.serialize_field("no", &self.no)?;
        __state.serialize_field("sv", &self.sv)?;
        __state.serialize_field("sp", &self.sp)?;
        __state.serialize_field("ev", &self.ev)?;
        __state.serialize_field("ep", &self.ep)?;
        __state.serialize_field("objs", &self.objs)?;
        __state.serialize_field("nodes", &self.nodes)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Sol {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["t", "nv", "no", "sv", "sp", "ev", "ep", "objs", "nodes"];
        let mut t = None;
        let mut nv = None;
        let mut no = None;
        let mut sv = None;
        let mut sp = None;
        let mut ev = None;
        let mut ep = None;
        let mut objs = None;
        let mut nodes = None;
        for __entry in ::serde::de::fields(__content, "struct Sol", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "t" => ::serde::de::set(&mut t, "t", __value)?,
                "nv" => ::serde::de::set(&mut nv, "nv", __value)?,
                "no" => ::serde::de::set(&mut no, "no", __value)?,
                "sv" => ::serde::de::set(&mut sv, "sv", __value)?,
                "sp" => ::serde::de::set(&mut sp, "sp", __value)?,
                "ev" => ::serde::de::set(&mut ev, "ev", __value)?,
                "ep" => ::serde::de::set(&mut ep, "ep", __value)?,
                "objs" => ::serde::de::set(&mut objs, "objs", __value)?,
                "nodes" => ::serde::de::set(&mut nodes, "nodes", __value)?,
                _ => {}
            }
        }
        Ok(Sol {
            t: ::serde::de::required(t, "t")?,
            nv: ::serde::de::required(nv, "nv")?,
            no: ::serde::de::required(no, "no")?,
            sv: ::serde::de::required(sv, "sv")?,
            sp: ::serde::de::required(sp, "sp")?,
            ev: ::serde::de::required(ev, "ev")?,
            ep: ::serde::de::required(ep, "ep")?,
            objs: ::serde::de::required(objs, "objs")?,
            nodes: ::serde::de::required(nodes, "nodes")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["t", "nv", "no", "sv", "sp", "ev", "ep", "objs", "nodes"]))
    }
}

#[derive(Debug, Clone)]
enum Op {
    New {
        cap: i64,
    },
    Add {
        s: Sol,
    },
    AddSorted {
        key: i64,
        s: Sol,
    },
    InsertAt {
        idx: i64,
        count: i64,
        s: Sol,
    },
    RemoveAt {
        idx: i64,
        count: i64,
    },
    Swap {
        i: i64,
        j: i64,
    },
    SetSize {
        n: i64,
    },
    SetAt {
        idx: i64,
        s: Sol,
    },
    GetAt {
        idx: i64,
    },
    Reset,
    Append {
        sols: Vec<Sol>,
    },
    Dump,
    Info,
    Classify {
        start: bool,
        a: Sol,
        b: Sol,
    },
    IsEqual {
        a: Sol,
        b: Sol,
    },
    GetIndex {
        obj: i64,
        flag: bool,
        s: Sol,
    },
    PointAt {
        idx: i64,
        end: bool,
        s: Sol,
    },
    PointOf {
        obj: i64,
        flag: bool,
        end: bool,
        s: Sol,
    },
    ObjIndexForParam {
        pidx: i64,
        s: Sol,
    },
    ParamInterval {
        pidx: i64,
        s: Sol,
    },
    ObjTol {
        idx: i64,
        s: Sol,
    },
    Copy {
        s: Sol,
    },
}

impl ::serde::Serialize for Op {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Op::New { cap } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"new")?;
                __state.serialize_field("cap", cap)?;
                __state.end()
            }
            Op::Add { s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"add")?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::AddSorted { key, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"add_sorted")?;
                __state.serialize_field("key", key)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::InsertAt { idx, count, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"insert_at")?;
                __state.serialize_field("idx", idx)?;
                __state.serialize_field("count", count)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::RemoveAt { idx, count } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"remove_at")?;
                __state.serialize_field("idx", idx)?;
                __state.serialize_field("count", count)?;
                __state.end()
            }
            Op::Swap { i, j } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"swap")?;
                __state.serialize_field("i", i)?;
                __state.serialize_field("j", j)?;
                __state.end()
            }
            Op::SetSize { n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"set_size")?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Op::SetAt { idx, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"set_at")?;
                __state.serialize_field("idx", idx)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::GetAt { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"get_at")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            Op::Reset => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"reset")?;
                __state.end()
            }
            Op::Append { sols } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"append")?;
                __state.serialize_field("sols", sols)?;
                __state.end()
            }
            Op::Dump => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"dump")?;
                __state.end()
            }
            Op::Info => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"info")?;
                __state.end()
            }
            Op::Classify { start, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"classify")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Op::IsEqual { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"is_equal")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Op::GetIndex { obj, flag, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"get_index")?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("flag", flag)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::PointAt { idx, end, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"point_at")?;
                __state.serialize_field("idx", idx)?;
                __state.serialize_field("end", end)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::PointOf { obj, flag, end, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 5)?;
                __state.serialize_field("op", &"point_of")?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("flag", flag)?;
                __state.serialize_field("end", end)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::ObjIndexForParam { pidx, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"obj_index_for_param")?;
                __state.serialize_field("pidx", pidx)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::ParamInterval { pidx, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"param_interval")?;
                __state.serialize_field("pidx", pidx)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::ObjTol { idx, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"obj_tol")?;
                __state.serialize_field("idx", idx)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::Copy { s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"copy")?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Op {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["new", "add", "add_sorted", "insert_at", "remove_at", "swap", "set_size", "set_at", "get_at", "reset", "append", "dump", "info", "classify", "is_equal", "get_index", "point_at", "point_of", "obj_index_for_param", "param_interval", "obj_tol", "copy"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Op", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "new" => {
                const __FIELDS: &[&str] = &["cap"];
                let mut cap = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::New", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "cap" => ::serde::de::set(&mut cap, "cap", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::New {
                    cap: ::serde::de::required(cap, "cap")?,
                })
            }
            "add" => {
                const __FIELDS: &[&str] = &["s"];
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Add", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Add {
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "add_sorted" => {
                const __FIELDS: &[&str] = &["key", "s"];
                let mut key = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::AddSorted", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "key" => ::serde::de::set(&mut key, "key", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::AddSorted {
                    key: ::serde::de::required(key, "key")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "insert_at" => {
                const __FIELDS: &[&str] = &["idx", "count", "s"];
                let mut idx = None;
                let mut count = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::InsertAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        "count" => ::serde::de::set(&mut count, "count", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::InsertAt {
                    idx: ::serde::de::required(idx, "idx")?,
                    count: ::serde::de::required(count, "count")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "remove_at" => {
                const __FIELDS: &[&str] = &["idx", "count"];
                let mut idx = None;
                let mut count = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::RemoveAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        "count" => ::serde::de::set(&mut count, "count", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::RemoveAt {
                    idx: ::serde::de::required(idx, "idx")?,
                    count: ::serde::de::required(count, "count")?,
                })
            }
            "swap" => {
                const __FIELDS: &[&str] = &["i", "j"];
                let mut i = None;
                let mut j = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Swap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "j" => ::serde::de::set(&mut j, "j", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Swap {
                    i: ::serde::de::required(i, "i")?,
                    j: ::serde::de::required(j, "j")?,
                })
            }
            "set_size" => {
                const __FIELDS: &[&str] = &["n"];
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::SetSize", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::SetSize {
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "set_at" => {
                const __FIELDS: &[&str] = &["idx", "s"];
                let mut idx = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::SetAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::SetAt {
                    idx: ::serde::de::required(idx, "idx")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "get_at" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::GetAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::GetAt {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "reset" => Ok(Op::Reset),
            "append" => {
                const __FIELDS: &[&str] = &["sols"];
                let mut sols = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Append", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "sols" => ::serde::de::set(&mut sols, "sols", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Append {
                    sols: ::serde::de::required(sols, "sols")?,
                })
            }
            "dump" => Ok(Op::Dump),
            "info" => Ok(Op::Info),
            "classify" => {
                const __FIELDS: &[&str] = &["start", "a", "b"];
                let mut start = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Classify", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Classify {
                    start: ::serde::de::required(start, "start")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "is_equal" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::IsEqual", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::IsEqual {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "get_index" => {
                const __FIELDS: &[&str] = &["obj", "flag", "s"];
                let mut obj = None;
                let mut flag = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::GetIndex", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::GetIndex {
                    obj: ::serde::de::required(obj, "obj")?,
                    flag: ::serde::de::required(flag, "flag")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "point_at" => {
                const __FIELDS: &[&str] = &["idx", "end", "s"];
                let mut idx = None;
                let mut end = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::PointAt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::PointAt {
                    idx: ::serde::de::required(idx, "idx")?,
                    end: ::serde::de::required(end, "end")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "point_of" => {
                const __FIELDS: &[&str] = &["obj", "flag", "end", "s"];
                let mut obj = None;
                let mut flag = None;
                let mut end = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::PointOf", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::PointOf {
                    obj: ::serde::de::required(obj, "obj")?,
                    flag: ::serde::de::required(flag, "flag")?,
                    end: ::serde::de::required(end, "end")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "obj_index_for_param" => {
                const __FIELDS: &[&str] = &["pidx", "s"];
                let mut pidx = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::ObjIndexForParam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "pidx" => ::serde::de::set(&mut pidx, "pidx", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::ObjIndexForParam {
                    pidx: ::serde::de::required(pidx, "pidx")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "param_interval" => {
                const __FIELDS: &[&str] = &["pidx", "s"];
                let mut pidx = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::ParamInterval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "pidx" => ::serde::de::set(&mut pidx, "pidx", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::ParamInterval {
                    pidx: ::serde::de::required(pidx, "pidx")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "obj_tol" => {
                const __FIELDS: &[&str] = &["idx", "s"];
                let mut idx = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::ObjTol", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::ObjTol {
                    idx: ::serde::de::required(idx, "idx")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "copy" => {
                const __FIELDS: &[&str] = &["s"];
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Copy", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Copy {
                    s: ::serde::de::required(s, "s")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    ops: Vec<Op>,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 1)?;
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ops"];
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ops"]))
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- Rust side ------------------------------------------------------------

fn obj(code: i64) -> Option<Obj> {
    (code >= 0).then_some(Obj(code))
}

fn obj_code(o: Option<Obj>) -> i64 {
    o.map_or(-1, |o| o.0)
}

fn usz(v: i64) -> Result<usize, HarnessError> {
    usize::try_from(v).map_err(|_| harness("negative index"))
}

fn to_sol(s: &Sol) -> Result<Solution<Obj>, HarnessError> {
    let t = SolutionType::from_code(s.t as i32).ok_or_else(|| harness("solution type"))?;
    let mut r = Solution::new();
    r.solution_type = t;
    r.num_variables = usz(s.nv)?;
    r.num_objects = usz(s.no)?;
    r.start = SolutionEnd {
        solution_value: s.sv,
        parameters: s.sp,
    };
    r.end = SolutionEnd {
        solution_value: s.ev,
        parameters: s.ep,
    };
    for (slot, &code) in r.objects.iter_mut().zip(&s.objs) {
        *slot = obj(code);
    }
    for (slot, &id) in r.nodes.iter_mut().zip(&s.nodes) {
        *slot = (id >= 0).then_some(NodeId(id as usize));
    }
    Ok(r)
}

fn put_end(of: &mut Vec<f64>, e: &SolutionEnd) {
    of.push(e.solution_value);
    of.extend(e.parameters);
}

fn put_sol(oi: &mut Vec<i64>, of: &mut Vec<f64>, s: &Solution<Obj>) {
    oi.extend([
        i64::from(s.solution_type.code()),
        s.num_variables as i64,
        s.num_objects as i64,
    ]);
    oi.extend(s.objects.iter().map(|&o| obj_code(o)));
    oi.extend(s.nodes.iter().map(|n| n.map_or(-1, |n| n.0 as i64)));
    put_end(of, &s.start);
    put_end(of, &s.end);
}

fn put_v(of: &mut Vec<f64>, v: Vec3) {
    of.extend([v.x, v.y, v.z]);
}

enum RunError {
    Rust(SolidError),
    Harness(HarnessError),
}

impl From<SolidError> for RunError {
    fn from(e: SolidError) -> Self {
        Self::Rust(e)
    }
}

impl From<HarnessError> for RunError {
    fn from(e: HarnessError) -> Self {
        Self::Harness(e)
    }
}

/// Applies one op to `arr`, appending its outputs.
fn apply(
    arr: &mut SolutionArray<Obj>,
    op: &Op,
    oi: &mut Vec<i64>,
    of: &mut Vec<f64>,
) -> Result<(), RunError> {
    match op {
        Op::New { cap } => *arr = SolutionArray::try_with_capacity(usz(*cap)?)?,
        Op::Add { s } => oi.push(arr.add(&to_sol(s)?) as i64),
        Op::AddSorted { key, s } => {
            let key = SortKey::from_code(*key as i32).ok_or_else(|| harness("sort key"))?;
            let r = arr.add_sorted_solution(&to_sol(s)?, key)?;
            oi.push(r.map_or(BIG_ULONG, |i| i as i64));
        }
        Op::InsertAt { idx, count, s } => {
            arr.try_insert_at(usz(*idx)?, &to_sol(s)?, usz(*count)?)?;
        }
        Op::RemoveAt { idx, count } => arr.remove_at(usz(*idx)?, usz(*count)?),
        Op::Swap { i, j } => arr.swap(usz(*i)?, usz(*j)?)?,
        Op::SetSize { n } => arr.try_set_size(usz(*n)?)?,
        Op::SetAt { idx, s } => arr.set_at(usz(*idx)?, &to_sol(s)?)?,
        Op::GetAt { idx } => put_sol(oi, of, &arr.get_at(usz(*idx)?)?),
        Op::Reset => arr.reset(),
        Op::Append { sols } => {
            let mut src = SolutionArray::new();
            for s in sols {
                src.add(&to_sol(s)?);
            }
            oi.push(arr.append(&src) as i64);
        }
        Op::Dump => {
            oi.push(arr.len() as i64);
            for k in 0..arr.len() {
                let s = *arr.get(k).ok_or_else(|| harness("dump index"))?;
                put_sol(oi, of, &s);
            }
        }
        Op::Info => {
            oi.push(arr.type_code());
            oi.push(i64::from(arr.is_kind_of(SolutionArray::<Obj>::TYPE)));
            oi.push(i64::from(arr.is_kind_of(OBJECT_TYPE)));
            oi.push(i64::from(arr.is_kind_of(CURVE_TYPE)));
        }
        Op::Classify { start, a, b } => oi.push(i64::from(
            to_sol(a)?
                .classify_solution_end(&to_sol(b)?, *start)?
                .code(),
        )),
        Op::IsEqual { a, b } => oi.push(i64::from(to_sol(a)?.is_equal(&to_sol(b)?)?)),
        Op::GetIndex { obj: o, flag, s } => match to_sol(s)?.index_of(obj(*o), *flag)? {
            Some((i, p)) => oi.extend([0, i as i64, p as i64]),
            None => oi.push(SM_ERR),
        },
        Op::PointAt { idx, end, s } => {
            let r = to_sol(s)?.point(usz(*idx)?, *end)?;
            put_point(oi, of, r);
        }
        Op::PointOf {
            obj: o,
            flag,
            end,
            s,
        } => {
            let r = to_sol(s)?.point_of(obj(*o), *flag, *end)?;
            put_point(oi, of, r);
        }
        Op::ObjIndexForParam { pidx, s } => {
            match to_sol(s)?.object_index_for_parameter_index(usz(*pidx)?)? {
                Some((i, d)) => oi.extend([0, i as i64, d as i64]),
                None => oi.push(SM_ERR),
            }
        }
        Op::ParamInterval { pidx, s } => match to_sol(s)?.parameter_interval(usz(*pidx)?)? {
            Some(ivl) => {
                oi.push(0);
                of.extend([ivl.min(), ivl.max()]);
            }
            None => oi.push(SM_ERR),
        },
        Op::ObjTol { idx, s } => of.push(to_sol(s)?.object_tolerance(usz(*idx)?)?),
        Op::Copy { s } => {
            let src = to_sol(s)?;
            let mut c = src;
            put_sol(oi, of, &c);
            c.reset();
            put_sol(oi, of, &c);
            let mut e = src.start;
            for k in 0..MAX_PARAMS {
                of.push(e.param(k)?);
            }
            e.reset();
            put_end(of, &e);
        }
    }
    Ok(())
}

fn put_point(oi: &mut Vec<i64>, of: &mut Vec<f64>, r: Option<(Vec3, Vec3)>) {
    match r {
        Some((p, q)) => {
            oi.push(0);
            put_v(of, p);
            put_v(of, q);
        }
        None => oi.push(SM_ERR),
    }
}

fn run_rust(ops: &[Op]) -> Result<(Vec<i64>, Vec<f64>), RunError> {
    let mut arr = SolutionArray::new();
    let (mut oi, mut of) = (Vec::new(), Vec::new());
    for op in ops {
        apply(&mut arr, op, &mut oi, &mut of)?;
    }
    Ok((oi, of))
}

// ---- generation -----------------------------------------------------------

/// Object codes a case draws from.
struct Pool {
    codes: Vec<i64>,
}

const SAFE_KINDS: [i64; 10] = [3, 6, 7, 8, 9, 10, 11, 12, 13, 14];
const GEOM_KINDS: [i64; 4] = [0, 1, 4, 5];

impl Pool {
    fn new(rng: &mut Rng) -> Self {
        let geom = rng.chance(0.25);
        let n = rng.range_i64(1, 4);
        let mut codes = Vec::new();
        for _ in 0..n {
            let kind = if geom && rng.chance(0.5) {
                *rng.choose(&GEOM_KINDS).unwrap_or(&0)
            } else if rng.chance(0.08) {
                VOLUME
            } else {
                *rng.choose(&SAFE_KINDS).unwrap_or(&14)
            };
            codes.push(kind * 100 + rng.range_i64(0, 2));
        }
        Self { codes }
    }

    fn pick(&self, rng: &mut Rng, null_rate: f64) -> i64 {
        if rng.chance(null_rate) {
            -1
        } else {
            *rng.choose(&self.codes).unwrap_or(&-1)
        }
    }
}

fn kind(code: i64) -> i64 {
    if code < 0 {
        -1
    } else {
        code / 100
    }
}

/// A value from a small palette, often nudged by a tolerance-scale amount, so that
/// equality and ordering ties are common.
fn value(rng: &mut Rng) -> f64 {
    let base = *rng
        .choose(&[0.0, 1.0, 2.0, -1.0, 0.5, 0.25, 1e-3, 3.0, 1e5, -2.5])
        .unwrap_or(&0.0);
    let base = if rng.chance(0.15) {
        rng.uniform(-10.0, 10.0)
    } else {
        base
    };
    let nudge = *rng
        .choose(&[
            0.0, 0.0, 0.0, 1e-14, 1e-13, 5e-13, 2e-12, 1e-9, 5e-7, 1e-6, 2e-6, 1e-4, 1e-2,
        ])
        .unwrap_or(&0.0);
    if rng.chance(0.5) {
        base + nudge
    } else {
        base - nudge
    }
}

fn gen_sol(rng: &mut Rng, pool: &Pool) -> Sol {
    let t = match rng.below(10) {
        0..=4 => 1,
        5..=7 => 2,
        8 => 3,
        _ => *rng.choose(&[0, 4]).unwrap_or(&4),
    };
    let nv = if rng.chance(0.1) {
        rng.range_i64(0, 10)
    } else {
        rng.range_i64(0, 4)
    };
    let no = if rng.chance(0.1) {
        rng.range_i64(0, 5)
    } else {
        rng.range_i64(0, 3)
    };
    let mut sp = [0.0; MAX_PARAMS];
    let mut ep = [0.0; MAX_PARAMS];
    let used = if rng.chance(0.2) {
        MAX_PARAMS
    } else {
        nv as usize
    };
    for (a, b) in sp.iter_mut().zip(ep.iter_mut()).take(used) {
        *a = value(rng);
        *b = if rng.chance(0.3) { *a } else { value(rng) };
    }
    let sv = if rng.chance(0.05) { 1e20 } else { value(rng) };
    let ev = if rng.chance(0.4) { sv } else { value(rng) };
    let mut objs = [-1; MAX_TREES];
    for (k, o) in objs.iter_mut().enumerate() {
        if (k as i64) < no {
            *o = pool.pick(rng, 0.1);
        } else if rng.chance(0.1) {
            *o = pool.pick(rng, 0.0);
        }
    }
    let mut nodes = [-1; MAX_TREES];
    for n in &mut nodes {
        if rng.chance(0.2) {
            *n = rng.range_i64(0, 4095);
        }
    }
    Sol {
        t,
        nv,
        no,
        sv,
        sp,
        ev,
        ep,
        objs,
        nodes,
    }
}

/// A solution close to `s`: same counts and objects, some values nudged.
fn near(rng: &mut Rng, s: &Sol) -> Sol {
    let mut o = s.clone();
    let nudge = |rng: &mut Rng, v: f64| -> f64 {
        if rng.chance(0.5) {
            v
        } else {
            v + *rng
                .choose(&[
                    1e-14, -1e-13, 1e-12, 1e-9, -1e-7, 1e-6, -3e-6, 1e-4, 0.5, -1.0,
                ])
                .unwrap_or(&0.0)
        }
    };
    o.sv = nudge(rng, o.sv);
    o.ev = nudge(rng, o.ev);
    for (a, b) in o.sp.iter_mut().zip(o.ep.iter_mut()) {
        *a = nudge(rng, *a);
        *b = nudge(rng, *b);
    }
    if rng.chance(0.15) {
        o.t = *rng.choose(&[1, 2, 3]).unwrap_or(&1);
    }
    if rng.chance(0.05) {
        o.nv = rng.range_i64(0, 10);
    }
    o
}

fn without(s: &mut Sol, rng: &mut Rng, bad: &[i64]) {
    for o in &mut s.objs {
        if bad.contains(&kind(*o)) {
            *o = rng.choose(&SAFE_KINDS).unwrap_or(&14) * 100;
            if bad.contains(&kind(*o)) {
                *o = 1400;
            }
        }
    }
}

fn non_null(s: &mut Sol) {
    for (k, o) in s.objs.iter_mut().enumerate().take(s.no as usize) {
        if *o < 0 {
            *o = 1400 + k as i64;
        }
    }
}

/// Makes `s` safe for `GetParameterInterval` paths (`IsEqual`, `AddSortedSolution`):
/// no volumes and, when the first object has parameters, no null objects (upstream
/// would dereference them).
fn interval_safe(s: &mut Sol, rng: &mut Rng) {
    without(s, rng, &[VOLUME]);
    if s.objs
        .first()
        .is_some_and(|&o| GEOM_KINDS.contains(&kind(o)))
    {
        non_null(s);
    }
}

fn gen_array(rng: &mut Rng) -> Inputs {
    let pool = Pool::new(rng);
    let mut ops = Vec::new();
    let mut model: SolutionArray<Obj> = SolutionArray::new();
    let mut prev: Vec<Sol> = Vec::new();
    if rng.chance(0.3) {
        ops.push(Op::New {
            cap: rng.range_i64(0, 12),
        });
    }
    let n = rng.range_i64(4, 40);
    let sorted = rng.chance(0.6);
    let key = rng.range_i64(0, 4);
    for _ in 0..n {
        let mut s = if !prev.is_empty() && rng.chance(0.35) {
            let base = rng
                .choose(&prev)
                .cloned()
                .unwrap_or_else(|| gen_sol(rng, &pool));
            near(rng, &base)
        } else {
            gen_sol(rng, &pool)
        };
        interval_safe(&mut s, rng);
        prev.push(s.clone());
        let size = model.len() as i64;
        let op = if sorted && rng.chance(0.75) {
            Op::AddSorted {
                key: if rng.chance(0.8) {
                    key
                } else {
                    rng.range_i64(0, 4)
                },
                s,
            }
        } else {
            match rng.below(12) {
                0..=2 => Op::Add { s },
                3 => Op::InsertAt {
                    idx: rng.range_i64(0, size + 2),
                    count: rng.range_i64(0, 3),
                    s,
                },
                4 if size > 0 => Op::RemoveAt {
                    idx: rng.range_i64(0, size + 1),
                    count: rng.range_i64(0, 3),
                },
                5 if size > 0 => Op::Swap {
                    i: rng.range_i64(0, size - 1),
                    j: rng.range_i64(0, size - 1),
                },
                6 => Op::SetSize {
                    n: rng.range_i64(0, size + 3),
                },
                7 if size > 0 => Op::SetAt {
                    idx: rng.range_i64(0, size - 1),
                    s,
                },
                8 if size > 0 => Op::GetAt {
                    idx: rng.range_i64(0, size - 1),
                },
                9 if rng.chance(0.2) => Op::Reset,
                10 => {
                    let m = rng.range_i64(0, 3);
                    let sols = (0..m)
                        .map(|_| {
                            let mut t = gen_sol(rng, &pool);
                            interval_safe(&mut t, rng);
                            t
                        })
                        .collect();
                    Op::Append { sols }
                }
                11 => Op::Dump,
                _ => Op::AddSorted {
                    key: rng.range_i64(0, 4),
                    s,
                },
            }
        };
        let (mut oi, mut of) = (Vec::new(), Vec::new());
        if apply(&mut model, &op, &mut oi, &mut of).is_err() {
            // unported on the Rust side: the case is deferred; stop growing it
            ops.push(op);
            break;
        }
        ops.push(op);
    }
    ops.push(Op::Dump);
    ops.push(Op::Info);
    Inputs { ops }
}

/// A solution `a` and one whose start (and end) parameters sit at, between,
/// below or above `a`'s ends, per variable mostly in one consistent way.
fn classify_pair(rng: &mut Rng, mut a: Sol) -> (Sol, Sol) {
    if rng.chance(0.15) {
        let o = near(rng, &a);
        return (a, o);
    }
    if a.nv == 0 && rng.chance(0.9) {
        a.nv = rng.range_i64(1, 3);
    }
    if a.t == 2 || rng.chance(0.5) {
        // a well-formed range: start below end in every parameter
        for (lo, hi) in a.sp.iter_mut().zip(a.ep.iter_mut()) {
            if *lo > *hi {
                std::mem::swap(lo, hi);
            } else if *lo == *hi && rng.chance(0.7) {
                *hi += 1.0;
            }
        }
    }
    let mut o = a.clone();
    o.t = *rng.choose(&[1, 1, 2, 3]).unwrap_or(&1);
    let mode = rng.below(6);
    let place = |rng: &mut Rng, lo: f64, hi: f64| -> f64 {
        let m = if rng.chance(0.85) { mode } else { rng.below(6) };
        let tiny = *rng.choose(&[0.0, 1e-14, -1e-14, 1e-11]).unwrap_or(&0.0);
        match m {
            0 => lo + tiny,
            1 => hi + tiny,
            2 => 0.5 * (lo + hi),
            3 => lo - 1.0,
            4 => hi + 1.0,
            _ => value(rng),
        }
    };
    for ((os, oe), (&lo, &hi)) in
        o.sp.iter_mut()
            .zip(o.ep.iter_mut())
            .zip(a.sp.iter().zip(&a.ep))
    {
        *os = place(rng, lo, hi);
        *oe = place(rng, lo, hi);
    }
    let vs = [a.sv, a.sv, a.sv, a.ev, a.sv + 1e-7, a.sv + 1e-3];
    o.sv = *rng.choose(&vs).unwrap_or(&a.sv);
    o.ev = *rng.choose(&vs).unwrap_or(&a.ev);
    (a, o)
}

/// One of `s`'s used objects (60%) or a pool object / null.
fn pick_used(rng: &mut Rng, s: &Sol, pool: &Pool) -> i64 {
    let used = s.objs.get(..s.no as usize).unwrap_or(&[]);
    if !used.is_empty() && rng.chance(0.6) {
        *rng.choose(used).unwrap_or(&-1)
    } else {
        pool.pick(rng, 0.2)
    }
}

fn gen_queries(rng: &mut Rng) -> Inputs {
    let pool = Pool::new(rng);
    let mut ops = Vec::new();
    for _ in 0..rng.range_i64(1, 6) {
        let mut s = gen_sol(rng, &pool);
        let op = match rng.below(9) {
            0 => {
                let (a, o) = classify_pair(rng, s);
                Op::Classify {
                    start: rng.chance(0.5),
                    a,
                    b: o,
                }
            }
            1 => {
                interval_safe(&mut s, rng);
                let mut o = if rng.chance(0.85) {
                    near(rng, &s)
                } else {
                    gen_sol(rng, &pool)
                };
                interval_safe(&mut o, rng);
                Op::IsEqual { a: s, b: o }
            }
            2 => {
                non_null(&mut s);
                let obj = pick_used(rng, &s, &pool);
                Op::GetIndex {
                    obj,
                    flag: rng.chance(0.6),
                    s,
                }
            }
            3 => {
                non_null(&mut s);
                let idx = rng.range_i64(0, s.no + 1);
                if let Some(o) = s.objs.get_mut(idx as usize).filter(|_| idx < s.no) {
                    if kind(*o) == POLY_VERTEX {
                        *o = 700;
                    }
                }
                Op::PointAt {
                    idx,
                    end: rng.chance(0.5),
                    s,
                }
            }
            4 => {
                non_null(&mut s);
                without(&mut s, rng, &[POLY_VERTEX]);
                let obj = pick_used(rng, &s, &pool);
                Op::PointOf {
                    obj,
                    flag: rng.chance(0.6),
                    end: rng.chance(0.5),
                    s,
                }
            }
            5 => Op::ObjIndexForParam {
                pidx: rng.range_i64(0, s.nv + 1),
                s,
            },
            6 => {
                interval_safe(&mut s, rng);
                Op::ParamInterval {
                    pidx: rng.range_i64(0, s.nv + 1),
                    s,
                }
            }
            7 => {
                let idx = rng.range_i64(0, s.no + 1);
                if let Some(o) = s.objs.get_mut(idx as usize).filter(|_| idx < s.no) {
                    *o = -1;
                }
                Op::ObjTol { idx, s }
            }
            _ => Op::Copy { s },
        };
        ops.push(op);
    }
    Inputs { ops }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.solution_array"
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let i: Inputs = case.parse()?;
        match run_rust(&i.ops) {
            Ok((oi, of)) => Ok(Output::new().ints("ints", oi).values("floats", of)),
            Err(RunError::Rust(e)) => {
                Ok(Output::unported(&e).unwrap_or_else(|| Output::err(format!("rust_error: {e}"))))
            }
            Err(RunError::Harness(e)) => Err(e),
        }
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let i = if rng.chance(0.5) {
            gen_array(rng)
        } else {
            gen_queries(rng)
        };
        serde_json::to_value(i).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }
}
