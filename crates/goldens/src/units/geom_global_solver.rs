// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.global_solver`: the base `SmGlobalSolver` traversal
//! (`SolveIt` over hand-built trees with every solver operation), its culling and
//! subdivision hooks, and `AddSortedSolution` / `IdenticalSolutions`.
//!
//! Ported from upstream `source/SMLib/src/SmGlobalSolver.cpp`; checked against its
//! golden. Rust: `solidcore::geom::global_solver`.
//!
//! A case is a program of ops: up to three trees of boxes, one solver, then solves,
//! setter calls, sorted insertions and direct `BranchMayContainAnswers` /
//! `FindBestSubdivisionNode` / `IdenticalSolutions` queries. The base
//! `LocalSolve` records the visited leaf combinations, so a solve's output is
//! the culled, ordered list of node tuples. Solution objects are null, opaque
//! stand-ins or an upstream line. Line handles expose the natural interval of
//! the same segment constructor and endpoints used by the native shim.
//!
//! Outputs: `ints` (statuses, flags, categories, counts, solution types, object
//! codes, node indices) and `floats` (best answer, tolerance, solution values and
//! parameters). Every run has at least [`MIN_GENERATED`] generated cases.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::global_solver::{
    GlobalSolve, GlobalSolver, OperationCategory, PreferredSolution, SolutionRequested,
    SolveRequest,
    SolverOperation, MAX_SOLVER_TREES,
};
use solidcore::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType, SortKey, MAX_PARAMS, MAX_TREES,
};
use solidcore::geom::tree::{AuxDataType, NodeId, Tree, TreeNode};
use solidcore::math::Vec3;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `SM_BIG_DOUBLE`.
const BIG: f64 = 1.0e20;

/// `geom.global_solver` runner.
pub struct Runner;

/// An object code: `0..99` an upstream line, `1400..1499` an opaque stand-in.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Obj(i64);

impl SolutionObject for Obj {
    fn kind(&self) -> ObjectKind {
        if self.0 < 100 {
            ObjectKind::Curve
        } else {
            ObjectKind::Other
        }
    }

    fn natural_interval(&self) -> Option<solidcore::geom::extent1d::Extent1d> {
        (0..100).contains(&self.0).then(|| {
            solidcore::curve::line::Line::from_points(
                Vec3::ZERO,
                Vec3::new(1.0, 2.0, 3.0),
                3,
            )
            .natural_interval()
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Node {
    p: i64,
    c1: i64,
    c2: i64,
    aux: i64,
    bbox: [f64; 6],
}

impl ::serde::Serialize for Node {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Node", 5)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("c1", &self.c1)?;
        __state.serialize_field("c2", &self.c2)?;
        __state.serialize_field("aux", &self.aux)?;
        __state.serialize_field("bbox", &self.bbox)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Node {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["p", "c1", "c2", "aux", "bbox"];
        let mut p = None;
        let mut c1 = None;
        let mut c2 = None;
        let mut aux = None;
        let mut bbox = None;
        for __entry in ::serde::de::fields(__content, "struct Node", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "c1" => ::serde::de::set(&mut c1, "c1", __value)?,
                "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                "aux" => ::serde::de::set(&mut aux, "aux", __value)?,
                "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                _ => {}
            }
        }
        Ok(Node {
            p: ::serde::de::required(p, "p")?,
            c1: ::serde::de::required(c1, "c1")?,
            c2: ::serde::de::required(c2, "c2")?,
            aux: ::serde::de::required(aux, "aux")?,
            bbox: ::serde::de::required(bbox, "bbox")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["p", "c1", "c2", "aux", "bbox"]))
    }
}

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
}

impl ::serde::Serialize for Sol {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Sol", 8)?;
        __state.serialize_field("t", &self.t)?;
        __state.serialize_field("nv", &self.nv)?;
        __state.serialize_field("no", &self.no)?;
        __state.serialize_field("sv", &self.sv)?;
        __state.serialize_field("sp", &self.sp)?;
        __state.serialize_field("ev", &self.ev)?;
        __state.serialize_field("ep", &self.ep)?;
        __state.serialize_field("objs", &self.objs)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Sol {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["t", "nv", "no", "sv", "sp", "ev", "ep", "objs"];
        let mut t = None;
        let mut nv = None;
        let mut no = None;
        let mut sv = None;
        let mut sp = None;
        let mut ev = None;
        let mut ep = None;
        let mut objs = None;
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
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["t", "nv", "no", "sv", "sp", "ev", "ep", "objs"]))
    }
}

#[derive(Debug, Clone)]
enum Op {
    Tree {
        nodes: Vec<Node>,
    },
    Solver {
        kind: i64,
        nvars: i64,
    },
    Set {
        sop: i64,
        req: i64,
        tol: f64,
        best: f64,
        cat: i64,
        at: f64,
        v: [[f64; 3]; 3],
    },
    Solve {
        sop: i64,
        req: i64,
        tol: f64,
        best: f64,
        v: [[f64; 3]; 3],
    },
    AddSorted {
        key: i64,
        combine: bool,
        s: Box<Sol>,
    },
    Dump,
    May {
        b: [i64; 3],
    },
    Best {
        b: [i64; 3],
    },
    Identical {
        a: Box<Sol>,
        b: Box<Sol>,
    },
    Reset,
}

impl ::serde::Serialize for Op {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Op::Tree { nodes } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"tree")?;
                __state.serialize_field("nodes", nodes)?;
                __state.end()
            }
            Op::Solver { kind, nvars } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"solver")?;
                __state.serialize_field("kind", kind)?;
                __state.serialize_field("nvars", nvars)?;
                __state.end()
            }
            Op::Set { sop, req, tol, best, cat, at, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 8)?;
                __state.serialize_field("op", &"set")?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("req", req)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("best", best)?;
                __state.serialize_field("cat", cat)?;
                __state.serialize_field("at", at)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Op::Solve { sop, req, tol, best, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 6)?;
                __state.serialize_field("op", &"solve")?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("req", req)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("best", best)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Op::AddSorted { key, combine, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"add_sorted")?;
                __state.serialize_field("key", key)?;
                __state.serialize_field("combine", combine)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Op::Dump => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"dump")?;
                __state.end()
            }
            Op::May { b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"may")?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Op::Best { b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"best")?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Op::Identical { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"identical")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Op::Reset => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"reset")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Op {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["tree", "solver", "set", "solve", "add_sorted", "dump", "may", "best", "identical", "reset"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Op", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "tree" => {
                const __FIELDS: &[&str] = &["nodes"];
                let mut nodes = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Tree", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "nodes" => ::serde::de::set(&mut nodes, "nodes", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Tree {
                    nodes: ::serde::de::required(nodes, "nodes")?,
                })
            }
            "solver" => {
                const __FIELDS: &[&str] = &["kind", "nvars"];
                let mut kind = None;
                let mut nvars = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Solver", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                        "nvars" => ::serde::de::set(&mut nvars, "nvars", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Solver {
                    kind: ::serde::de::required(kind, "kind")?,
                    nvars: ::serde::de::required(nvars, "nvars")?,
                })
            }
            "set" => {
                const __FIELDS: &[&str] = &["sop", "req", "tol", "best", "cat", "at", "v"];
                let mut sop = None;
                let mut req = None;
                let mut tol = None;
                let mut best = None;
                let mut cat = None;
                let mut at = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Set", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "req" => ::serde::de::set(&mut req, "req", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "best" => ::serde::de::set(&mut best, "best", __value)?,
                        "cat" => ::serde::de::set(&mut cat, "cat", __value)?,
                        "at" => ::serde::de::set(&mut at, "at", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Set {
                    sop: ::serde::de::required(sop, "sop")?,
                    req: ::serde::de::required(req, "req")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    best: ::serde::de::required(best, "best")?,
                    cat: ::serde::de::required(cat, "cat")?,
                    at: ::serde::de::required(at, "at")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "solve" => {
                const __FIELDS: &[&str] = &["sop", "req", "tol", "best", "v"];
                let mut sop = None;
                let mut req = None;
                let mut tol = None;
                let mut best = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Solve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "req" => ::serde::de::set(&mut req, "req", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "best" => ::serde::de::set(&mut best, "best", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Solve {
                    sop: ::serde::de::required(sop, "sop")?,
                    req: ::serde::de::required(req, "req")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    best: ::serde::de::required(best, "best")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "add_sorted" => {
                const __FIELDS: &[&str] = &["key", "combine", "s"];
                let mut key = None;
                let mut combine = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::AddSorted", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "key" => ::serde::de::set(&mut key, "key", __value)?,
                        "combine" => ::serde::de::set(&mut combine, "combine", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::AddSorted {
                    key: ::serde::de::required(key, "key")?,
                    combine: ::serde::de::required(combine, "combine")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "dump" => Ok(Op::Dump),
            "may" => {
                const __FIELDS: &[&str] = &["b"];
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::May", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::May {
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "best" => {
                const __FIELDS: &[&str] = &["b"];
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Best", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Best {
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "identical" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Identical", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Identical {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "reset" => Ok(Op::Reset),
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

fn usz(v: i64) -> Result<usize, HarnessError> {
    usize::try_from(v).map_err(|_| harness("negative index"))
}

fn link(v: i64) -> Result<Option<NodeId>, HarnessError> {
    Ok(if v < 0 { None } else { Some(NodeId(usz(v)?)) })
}

fn build_tree(nodes: &[Node]) -> Result<Tree<Obj>, HarnessError> {
    let mut t = Tree::new(None);
    for n in nodes {
        let mut node = TreeNode::new();
        node.parent = link(n.p)?;
        node.child1 = link(n.c1)?;
        node.child2 = link(n.c2)?;
        node.aux_type = AuxDataType::from_code(n.aux as i32).ok_or_else(|| harness("aux type"))?;
        let b = n.bbox;
        node.bbox = Extent3d::from_bounds(b[0], b[1], b[2], b[3], b[4], b[5]);
        t.add_node(node);
    }
    t.set_top_node(Some(NodeId(0)));
    Ok(t)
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
        *slot = (code >= 0).then_some(Obj(code));
    }
    Ok(r)
}

fn put_end(of: &mut Vec<f64>, e: &SolutionEnd) {
    of.push(e.solution_value);
    of.extend(e.parameters);
}

fn vecs(v: &[[f64; 3]; 3]) -> Vec<Vec3> {
    v.iter().map(|&a| Vec3::from_array(a)).collect()
}

fn operation(code: i64) -> Result<SolverOperation, HarnessError> {
    SolverOperation::from_code(code as i32).ok_or_else(|| harness("solver operation"))
}

fn requested(code: i64) -> Result<SolutionRequested, HarnessError> {
    SolutionRequested::from_code(code as i32).ok_or_else(|| harness("solution requested"))
}

fn branch(b: &[i64; 3]) -> Result<[Option<NodeId>; MAX_SOLVER_TREES], HarnessError> {
    Ok([link(b[0])?, link(b[1])?, link(b[2])?])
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

/// Upstream status of a solver result: `0`, or the code of an upstream error.
fn status(r: Result<(), SolidError>) -> Result<i64, RunError> {
    match r {
        Ok(()) => Ok(0),
        Err(err) if solidcore::error::upstream_status(&err).is_some() => Ok(i64::from(solidcore::error::upstream_status(&err).unwrap_or(-1))),
        Err(e) => Err(RunError::Rust(e)),
    }
}

fn run_rust(ops: &[Op]) -> Result<(Vec<i64>, Vec<f64>), RunError> {
    let mut trees = Vec::new();
    let mut seen_solver = false;
    for op in ops {
        match op {
            Op::Tree { nodes } if !seen_solver => trees.push(build_tree(nodes)?),
            Op::Tree { .. } => return Err(harness("tree after solver").into()),
            Op::Solver { .. } => seen_solver = true,
            _ => {}
        }
    }
    let tree = |i: usize| trees.get(i).ok_or_else(|| harness("missing tree"));
    let (mut oi, mut of) = (Vec::new(), Vec::new());
    let mut solver: Option<GlobalSolver<'_, Obj>> = None;
    for op in ops {
        if let Op::Solver { kind, nvars } = op {
            let nv = usz(*nvars)?;
            let mut s = match kind {
                0 => GlobalSolver::new(),
                1 => GlobalSolver::with_tree(tree(0)?, nv),
                _ => GlobalSolver::with_trees(tree(0)?, tree(1)?, nv),
            };
            if *kind == 3 {
                s.trees[2] = Some(tree(2)?);
                s.set_num_trees(3);
            }
            solver = Some(s);
            continue;
        }
        if let Op::Tree { .. } = op {
            continue;
        }
        let s = solver.as_mut().ok_or_else(|| harness("no solver"))?;
        match op {
            Op::Set {
                sop,
                req,
                tol,
                best,
                cat,
                at,
                v,
            } => {
                s.set_solver_operation(operation(*sop)?);
                s.set_solution_requested(requested(*req)?);
                s.set_3d_tolerance(*tol);
                s.set_best_answer_so_far_sq(*best);
                s.set_operation_category(
                    OperationCategory::from_code(*cat as i32).ok_or_else(|| harness("category"))?,
                );
                s.set_at_distance(*at);
                s.opt_vectors = vecs(v);
            }
            Op::Solve {
                sop,
                req,
                tol,
                best,
                v,
            } => {
                let mut arr = std::mem::take(&mut s.solutions);
                let opt_vectors = vecs(v);
                let request = SolveRequest {
                    operation: operation(*sop)?,
                    solution_requested: requested(*req)?,
                    tolerance_3d: *tol,
                    best_answer_so_far_sq: *best,
                    opt_vectors: &opt_vectors,
                };
                let r = s.solve_it(&request, &mut arr);
                s.solutions = arr;
                oi.push(status(r)?);
            }
            Op::AddSorted { key, combine, s: sol } => {
                let key = SortKey::from_code(*key as i32).ok_or_else(|| harness("sort key"))?;
                s.add_sorted_solution(&to_sol(sol)?, key, *combine)?;
            }
            Op::Dump => {
                oi.extend([
                    i64::from(s.category.code()),
                    i64::from(s.projected_operation),
                    s.solutions.len() as i64,
                ]);
                of.extend([s.best_answer_so_far_sq, s.at_distance_sq, s.tolerance_3d]);
                for sol in s.solutions.as_slice() {
                    oi.extend([
                        i64::from(sol.solution_type.code()),
                        sol.num_variables as i64,
                        sol.num_objects as i64,
                    ]);
                    oi.extend(sol.objects.iter().map(|o| o.map_or(-1, |o| o.0)));
                    oi.extend(sol.nodes.iter().map(|n| n.map_or(-1, |n| n.0 as i64)));
                    put_end(&mut of, &sol.start);
                    put_end(&mut of, &sol.end);
                }
            }
            Op::May { b } => {
                let r = s.branch_may_contain_answers(&branch(b)?)?;
                oi.push(i64::from(r));
            }
            Op::Best { b } => {
                let br = branch(b)?;
                oi.push(i64::from(s.are_ready_for_local_solve(&br)?));
                match s.find_best_subdivision_node(&br) {
                    Ok((i, swap)) => oi.extend([0, i as i64, i64::from(swap)]),
                    Err(e) => oi.push(status(Err(e))?),
                }
            }
            Op::Identical { a, b } => {
                let (pair, pref) = s.identical_solutions(&to_sol(a)?, &to_sol(b)?)?;
                oi.push(i64::from(pair.code()));
                oi.push(match pref {
                    None => 0,
                    Some(PreferredSolution::First) => 1,
                    Some(PreferredSolution::Second) => 2,
                });
            }
            Op::Reset => s.solutions.reset(),
            Op::Tree { .. } | Op::Solver { .. } => {}
        }
    }
    Ok((oi, of))
}

// ---- generation -----------------------------------------------------------

/// Operations whose culling or subdivision reads the second branch slot (the
/// shim's `two_tree_op`).
fn two_tree_op(op: i64) -> bool {
    matches!(op, 3 | 4 | 6 | 8 | 9 | 11..=19 | 23)
}

const RAYFIRE: i64 = 8;
const SIGNED_3D_MIN: i64 = 9;
const ROTATED: i64 = 17;
const PERSPECTIVE: i64 = 18;

/// A random box: centre in `[-6, 6]^3`, half sizes up to `size` (sometimes flat
/// or point sized).
fn rand_box(rng: &mut Rng, size: f64, near: Option<[f64; 3]>) -> [f64; 6] {
    let c = match near {
        Some(n) => {
            let d = rng.point3(-2.0, 2.0);
            [n[0] + d[0], n[1] + d[1], n[2] + d[2]]
        }
        None => rng.point3(-6.0, 6.0),
    };
    let mut h = [0.0; 3];
    for x in &mut h {
        *x = if rng.chance(0.08) { 0.0 } else { rng.uniform(0.02, size) };
    }
    [c[0] - h[0], c[1] - h[1], c[2] - h[2], c[0] + h[0], c[1] + h[1], c[2] + h[2]]
}

/// A tree in breadth-first order (children after their parent): every inner
/// node splits its box along one axis into two shrunk, possibly overlapping
/// halves. `max_nodes == 1` gives a single leaf.
fn gen_tree(rng: &mut Rng, max_nodes: usize, near: Option<[f64; 3]>) -> Vec<Node> {
    let top_size = *rng.choose(&[0.5, 2.0, 4.0]).unwrap_or(&2.0);
    let surface = rng.chance(0.2);
    let aux_of = |rng: &mut Rng| -> i64 {
        if surface {
            *rng.choose(&[3, 3, 3, 6, 4]).unwrap_or(&3)
        } else {
            *rng.choose(&[0, 1, 1, 2, 8]).unwrap_or(&1)
        }
    };
    let mut nodes = vec![Node {
        p: -1,
        c1: -1,
        c2: -1,
        aux: aux_of(rng),
        bbox: rand_box(rng, top_size, near),
    }];
    let depth_limit = rng.range_i64(0, 5);
    let mut depth = vec![0i64];
    let mut k = 0;
    while k < nodes.len() {
        let d = depth.get(k).copied().unwrap_or(0);
        if nodes.len() + 2 <= max_nodes && d < depth_limit && rng.chance(0.85) {
            let b = nodes.get(k).map_or([0.0; 6], |n| n.bbox);
            let axis = rng.below(3) as usize;
            let split = rng.uniform(0.3, 0.7);
            let overlap = if rng.chance(0.3) { rng.uniform(0.0, 0.2) } else { 0.0 };
            let mut lo = b;
            let mut hi = b;
            if let (Some(&a0), Some(&a1)) = (b.get(axis), b.get(axis + 3)) {
                let mid = a0 + split * (a1 - a0);
                if let Some(x) = lo.get_mut(axis + 3) {
                    *x = mid + overlap * (a1 - a0);
                }
                if let Some(x) = hi.get_mut(axis) {
                    *x = mid - overlap * (a1 - a0);
                }
            }
            for half in [&mut lo, &mut hi] {
                // shrink the other axes a little, as curve hulls do
                for j in 0..3 {
                    if j != axis && rng.chance(0.5) {
                        let (f0, f1) = (rng.uniform(0.0, 0.3), rng.uniform(0.0, 0.3));
                        let (Some(&h0), Some(&h1)) = (half.get(j), half.get(j + 3)) else {
                            continue;
                        };
                        let w = h1 - h0;
                        if let Some(x) = half.get_mut(j) {
                            *x += f0 * w;
                        }
                        if let Some(x) = half.get_mut(j + 3) {
                            *x -= f1 * w;
                        }
                    }
                }
            }
            let c1 = nodes.len() as i64;
            let c2 = c1 + 1;
            for (bbox, _) in [(lo, 0), (hi, 1)] {
                nodes.push(Node {
                    p: k as i64,
                    c1: -1,
                    c2: -1,
                    aux: aux_of(rng),
                    bbox,
                });
                depth.push(d + 1);
            }
            if let Some(n) = nodes.get_mut(k) {
                n.c1 = c1;
                n.c2 = c2;
            }
        }
        k += 1;
    }
    nodes
}

fn unit_vec(rng: &mut Rng) -> [f64; 3] {
    loop {
        let p = rng.point3(-1.0, 1.0);
        let l = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        if l > 0.1 {
            return [p[0] / l, p[1] / l, p[2] / l];
        }
    }
}

fn axis_vec(rng: &mut Rng) -> [f64; 3] {
    match rng.below(4) {
        0 => [1.0, 0.0, 0.0],
        1 => [0.0, 1.0, 0.0],
        2 => [0.0, 0.0, 1.0],
        _ => unit_vec(rng),
    }
}

fn gen_vecs(rng: &mut Rng, sop: i64) -> [[f64; 3]; 3] {
    match sop {
        ROTATED => {
            let axis = axis_vec(rng);
            // a unit x axis perpendicular to the rotation axis
            let t = if axis[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
            let x = [
                axis[1] * t[2] - axis[2] * t[1],
                axis[2] * t[0] - axis[0] * t[2],
                axis[0] * t[1] - axis[1] * t[0],
            ];
            let l = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
            [rng.point3(-3.0, 3.0), axis, [x[0] / l, x[1] / l, x[2] / l]]
        }
        PERSPECTIVE => {
            let n = axis_vec(rng);
            let p = rng.point3(-2.0, 2.0);
            let d = rng.uniform(15.0, 40.0);
            [p, n, [p[0] + d * n[0], p[1] + d * n[1], p[2] + d * n[2]]]
        }
        _ => [axis_vec(rng), if rng.chance(0.7) { axis_vec(rng) } else { rng.point3(-4.0, 4.0) }, axis_vec(rng)],
    }
}

fn gen_tol(rng: &mut Rng) -> f64 {
    *rng.choose(&[0.0, 1e-6, 1e-3, 0.05, 0.3, 1.0]).unwrap_or(&0.0)
}

fn gen_best(rng: &mut Rng, sop: i64) -> f64 {
    match rng.below(6) {
        0 => 0.0,
        1 | 2 => BIG,
        3 if matches!(sop, 9 | 10 | 11 | 21 | 23) => -rng.uniform(0.0, 30.0),
        _ => rng.uniform(0.0, 60.0),
    }
}

/// A value from a small palette, often nudged by a tolerance-scale amount.
fn value(rng: &mut Rng) -> f64 {
    let base = *rng.choose(&[0.0, 1.0, 2.0, -1.0, 0.5, 0.25, 1e-3, 3.0, -2.5]).unwrap_or(&0.0);
    let base = if rng.chance(0.15) { rng.uniform(-10.0, 10.0) } else { base };
    let nudge = *rng
        .choose(&[0.0, 0.0, 0.0, 1e-14, 5e-13, 2e-12, 1e-9, 5e-7, 2e-6, 1e-4, 1e-2])
        .unwrap_or(&0.0);
    if rng.chance(0.5) {
        base + nudge
    } else {
        base - nudge
    }
}

/// A solution value: small positive deviations mostly (signed when asked).
fn sol_value(rng: &mut Rng, signed: bool) -> f64 {
    let v = match rng.below(8) {
        0 => 0.0,
        1 => 1e-12,
        2 => 1e-9,
        3 => rng.uniform(0.0, 0.01),
        4 => 1e20,
        _ => rng.uniform(0.0, 5.0),
    };
    if signed && rng.chance(0.4) {
        -v
    } else {
        v
    }
}

/// Objects a sorted-insertion program draws from.
struct Pool {
    codes: Vec<i64>,
}

impl Pool {
    fn new(rng: &mut Rng) -> Self {
        let mut codes = vec![1400, 1401];
        if rng.chance(0.1) {
            codes.extend([0, 1]);
        }
        Self { codes }
    }

    fn pick(&self, rng: &mut Rng) -> i64 {
        if rng.chance(0.3) {
            -1
        } else {
            *rng.choose(&self.codes).unwrap_or(&-1)
        }
    }
}

fn gen_sol(rng: &mut Rng, pool: &Pool, signed: bool, rayfire: bool) -> Sol {
    let t = match rng.below(10) {
        0..=4 => 1,
        5..=8 => 2,
        _ => *rng.choose(&[0, 3, 4]).unwrap_or(&1),
    };
    let nv = if rng.chance(0.08) { rng.range_i64(0, 10) } else { rng.range_i64(0, 3) };
    let no = rng.range_i64(0, 2);
    let mut sp = [0.0; MAX_PARAMS];
    let mut ep = [0.0; MAX_PARAMS];
    for (a, b) in sp.iter_mut().zip(ep.iter_mut()).take(nv as usize) {
        *a = value(rng);
        *b = if rng.chance(0.2) { *a } else { *a + rng.uniform(0.0, 2.0) };
    }
    let sv = sol_value(rng, signed);
    let ev = if rng.chance(0.5) { sv } else { sol_value(rng, signed) };
    let mut objs = [-1; MAX_TREES];
    let shared = pool.pick(rng);
    for (k, o) in objs.iter_mut().enumerate() {
        if (k as i64) < no {
            *o = if rng.chance(0.7) { shared } else { pool.pick(rng) };
        }
    }
    let mut s = Sol {
        t,
        nv,
        no,
        sv,
        sp,
        ev,
        ep,
        objs,
    };
    make_safe(&mut s, rayfire);
    s
}

/// The shim's safety rules: a first curve object needs non-null objects; the
/// RAYFIRE trim needs a null first object.
fn make_safe(s: &mut Sol, rayfire: bool) {
    if rayfire {
        s.objs[0] = -1;
    }
    if s.no > 0 && (0..100).contains(&s.objs[0]) {
        for (k, o) in s.objs.iter_mut().enumerate().take(s.no as usize) {
            if *o < 0 {
                *o = 1400 + k as i64;
            }
        }
    }
}

/// A solution close to `s`: same counts and objects, some values nudged.
fn near(rng: &mut Rng, s: &Sol, rayfire: bool) -> Sol {
    let mut o = s.clone();
    let nudge = |rng: &mut Rng, v: f64| -> f64 {
        if rng.chance(0.5) {
            v
        } else {
            v + *rng
                .choose(&[1e-14, -1e-13, 1e-12, 1e-9, -1e-7, 5e-7, 2e-5, -3e-5, 1e-4, 0.5, -1.0])
                .unwrap_or(&0.0)
        }
    };
    o.sv = nudge(rng, o.sv);
    o.ev = nudge(rng, o.ev);
    for (a, b) in o.sp.iter_mut().zip(o.ep.iter_mut()) {
        *a = nudge(rng, *a);
        *b = nudge(rng, *b);
    }
    if rng.chance(0.25) {
        o.t = *rng.choose(&[1, 2]).unwrap_or(&1);
    }
    // a point inside / at the ends of a range
    if rng.chance(0.25) && s.t == 2 {
        o.t = 1;
        let f = *rng.choose(&[0.0, 0.5, 1.0, 0.25]).unwrap_or(&0.5);
        for (a, (&lo, &hi)) in o.sp.iter_mut().zip(s.sp.iter().zip(&s.ep)) {
            *a = lo + f * (hi - lo);
        }
        o.sv = if rng.chance(0.5) { s.sv * 1e-3 } else { s.sv };
    }
    make_safe(&mut o, rayfire);
    o
}

/// A program of sorted insertions (and pairwise identity queries) under one
/// set of solver settings.
fn gen_sorted(rng: &mut Rng) -> Inputs {
    let pool = Pool::new(rng);
    let sop = if rng.chance(0.4) {
        *rng.choose(&[0, 3, 4, 8, 12, 13, 14, 15, 9, 11, 23]).unwrap_or(&0)
    } else {
        rng.range_i64(0, 24)
    };
    let cat = if rng.chance(0.7) {
        match sop {
            3 | 8 | 12 | 14 | 20 => 0,
            4 | 13 | 15 => 1,
            9 | 10 | 11 | 21 | 23 => 2,
            _ => 3,
        }
    } else {
        rng.range_i64(0, 3)
    };
    let signed = cat == 2;
    let rayfire = sop == RAYFIRE;
    let mut ops = vec![
        Op::Solver {
            kind: 0,
            nvars: rng.range_i64(0, 3),
        },
        Op::Set {
            sop,
            req: *rng.choose(&[1, 1, 0, 3]).unwrap_or(&1),
            tol: gen_tol(rng),
            best: gen_best(rng, sop),
            cat,
            at: rng.uniform(0.0, 3.0),
            v: gen_vecs(rng, sop),
        },
    ];
    let key = rng.range_i64(0, 4);
    let combine = rng.chance(0.7);
    let mut prev: Vec<Sol> = Vec::new();
    for _ in 0..rng.range_i64(2, 30) {
        let s = match prev.last() {
            Some(_) if rng.chance(0.45) => {
                let base = rng.choose(&prev).cloned().unwrap_or_else(|| gen_sol(rng, &pool, signed, rayfire));
                near(rng, &base, rayfire)
            }
            _ => gen_sol(rng, &pool, signed, rayfire),
        };
        prev.push(s.clone());
        if rng.chance(0.1) {
            let b = if prev.len() > 1 && rng.chance(0.5) {
                rng.choose(&prev).cloned().unwrap_or_else(|| s.clone())
            } else {
                near(rng, &s, rayfire)
            };
            ops.push(Op::Identical {
                a: Box::new(s.clone()),
                b: Box::new(b),
            });
        }
        ops.push(Op::AddSorted {
            key: if rng.chance(0.85) { key } else { rng.range_i64(0, 4) },
            combine: if rng.chance(0.9) { combine } else { !combine },
            s: Box::new(s),
        });
        if rng.chance(0.1) {
            ops.push(Op::Dump);
        }
        if rng.chance(0.03) {
            ops.push(Op::Reset);
        }
    }
    ops.push(Op::Dump);
    Inputs { ops }
}

/// A solve over generated trees, plus direct culling / subdivision queries.
fn gen_solve(rng: &mut Rng) -> Inputs {
    let sop = rng.range_i64(0, 24);
    let two = two_tree_op(sop);
    // solver tree count
    let ntrees: i64 = if two {
        if matches!(sop, RAYFIRE | SIGNED_3D_MIN) || rng.chance(0.9) {
            2
        } else {
            1
        }
    } else {
        *rng.choose(&[0, 1, 2, 2, 2, 3]).unwrap_or(&2)
    };
    let max_nodes = *rng.choose(&[7, 15, 31, 63]).unwrap_or(&15);
    let mut ops = Vec::new();
    let mut sizes = Vec::new();
    let tree_count = if ntrees == 0 { rng.range_i64(0, 1) } else { ntrees };
    let mut first_center: Option<[f64; 3]> = None;
    let mut centers = Vec::new();
    for i in 0..tree_count {
        let near = if rng.chance(0.75) { first_center } else { None };
        let nodes = if sop == RAYFIRE && i == 0 {
            gen_tree(rng, 1, None)
        } else {
            gen_tree(rng, max_nodes, near)
        };
        let b = nodes.first().map_or([0.0; 6], |n| n.bbox);
        let c = [0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5])];
        if i == 0 {
            first_center = Some(if sop == RAYFIRE { [b[0], b[1], b[2]] } else { c });
        }
        centers.push(c);
        sizes.push(nodes.len() as i64);
        ops.push(Op::Tree { nodes });
    }
    let kind = if ntrees == 3 { 3 } else { ntrees };
    ops.push(Op::Solver {
        kind,
        nvars: rng.range_i64(0, 4),
    });
    let mut v = gen_vecs(rng, sop);
    if let (Some(o), Some(t)) = (first_center, centers.get(1)) {
        if matches!(sop, RAYFIRE | SIGNED_3D_MIN) && rng.chance(0.8) {
            // aim the ray / direction at the second tree
            let n = rng.point3(-0.3, 0.3);
            let d = [t[0] - o[0] + n[0], t[1] - o[1] + n[1], t[2] - o[2] + n[2]];
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if l > 1e-3 {
                v[0] = [d[0] / l, d[1] / l, d[2] / l];
            }
        }
    }
    let at = rng.uniform(0.0, 12.0);
    if sop == 6 || rng.chance(0.2) {
        // SetAtDistance (and the other setters) before the solve
        ops.push(Op::Set {
            sop,
            req: 1,
            tol: 0.0,
            best: 0.0,
            cat: 3,
            at,
            v,
        });
    }
    let tol = gen_tol(rng);
    let best = gen_best(rng, sop);
    let req = *rng.choose(&[1, 1, 0, 3]).unwrap_or(&1);
    ops.push(Op::Solve { sop, req, tol, best, v });
    ops.push(Op::Dump);

    // direct hook queries on random branches
    let pick = |rng: &mut Rng, i: usize| -> i64 {
        sizes.get(i).map_or(-1, |&n| rng.range_i64(0, n - 1))
    };
    for _ in 0..rng.range_i64(0, 4) {
        let qop = if rng.chance(0.8) { sop } else { rng.range_i64(0, 24) };
        let mut b = [-1i64; 3];
        for (i, slot) in b.iter_mut().enumerate().take(ntrees as usize) {
            *slot = pick(rng, i);
        }
        let ok_two = !two_tree_op(qop) || ntrees == 1 || ntrees == 2;
        if !ok_two || (ntrees == 0 && two_tree_op(qop)) {
            continue;
        }
        ops.push(Op::Set {
            sop: qop,
            req: 1,
            tol: gen_tol(rng),
            best: gen_best(rng, qop),
            cat: rng.range_i64(0, 3),
            at: rng.uniform(0.0, 12.0),
            v: gen_vecs(rng, qop),
        });
        ops.push(Op::May { b });
        let best_ok = if matches!(qop, RAYFIRE | SIGNED_3D_MIN) {
            ntrees == 2 && (qop != RAYFIRE || rayfire_best_safe(&ops, b))
        } else {
            true
        };
        if best_ok {
            ops.push(Op::Best { b });
        }
    }

    // sometimes add sorted solutions on top of the solve's node solutions
    if rng.chance(0.15) {
        let pool = Pool { codes: vec![1400] };
        for _ in 0..rng.range_i64(1, 5) {
            let s = gen_sol(rng, &pool, false, true);
            ops.push(Op::AddSorted {
                key: rng.range_i64(0, 4),
                combine: rng.chance(0.5),
                s: Box::new(s),
            });
        }
        ops.push(Op::Dump);
    }
    Inputs { ops }
}

/// The shim's RAYFIRE `FindBestSubdivisionNode` rule: the second slot's node
/// has children, or no slot's node does.
fn rayfire_best_safe(ops: &[Op], b: [i64; 3]) -> bool {
    let trees: Vec<&Vec<Node>> = ops
        .iter()
        .filter_map(|o| if let Op::Tree { nodes } = o { Some(nodes) } else { None })
        .collect();
    let has_children = |i: usize| -> bool {
        let idx = b.get(i).copied().unwrap_or(-1);
        trees
            .get(i)
            .and_then(|t| t.get(usize::try_from(idx).ok()?))
            .is_some_and(|n| n.c1 >= 0)
    };
    has_children(1) || (!has_children(0) && !has_children(1))
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.global_solver"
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
        let i = if rng.chance(0.55) { gen_solve(rng) } else { gen_sorted(rng) };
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

