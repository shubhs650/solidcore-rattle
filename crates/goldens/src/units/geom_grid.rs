// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.grid`: uniform voxel grids and their 3DDDA ray walk.
//!
//! Ported from upstream `source/SMLib/src/SmGrid.cpp`; checked against its golden.
//! Rust: `solidcore::geom::grid`.
//!
//! A case is a grid (`SmGrid(bbox, lSize)`) plus a program run against it on both
//! sides: `add` (`AddElement` with poly B-rep or user data), `add_hier`
//! (`AddHierarchyElement` of a base or surface hierarchy element), `find`
//! (`FindVoxelsInBox`), `address` (`GetVoxelAddress`), `voxel_box`
//! (`GetVoxelBBox`), `setup` (`Setup3DDDA`), `step` (`Step3DDDA`), `dump` (every
//! voxel's element and hierarchy lists, `GetType`, `GetElement`, bounding spheres
//! and boxes of the elements, voxel size, voxel tolerance, current mark) and `expand`
//! (`ExpandHierarchy` of a base-class element).
//!
//! Outputs: `ints` (statuses, flags, voxel addresses, element type codes and
//! object ids, hierarchy indices, 3DDDA steps) and `floats` (boxes, spheres, ray
//! parameters and the 3DDDA state after every setup and step). Every run has at
//! least [`MIN_GENERATED`] generated cases.
//!
//! Surface elements need a real surface and its cache, so they come only from the
//! `define_surface` / `add_cached_hier` / `expand_cached` / `add_cached_leaf` /
//! `observe_cached` ops, which opt into real, explicitly defined surface caches
//! (`SurfaceGridElement::init`, `Grid::expand_hierarchy` and `Grid::add_surface_node`
//! run on the node of the actual cache). They do not resolve the opaque object labels
//! of `add_hier { surface: true }`, which can be dumped but not expanded. For those
//! labels, `expand` emits the shim's -2 skip sentinel without changing the grid.
//! The observer records cache leaf order, surface identities, pool order, voxel
//! memberships and all surface-leaf fields, in addition to the original dumps.
#[allow(unused_imports)]
use ::solidcore::methods::*;


#[path = "geom_grid/native.rs"]
mod native;

#[cfg(test)]
#[path = "geom_grid/tests.rs"]
mod native_tests;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::grid::{
    ElementId, ElementSource, Grid, GridItem, HierarchyElement, HierarchyId, SurfaceGridElement,
};
use solidcore::geom::tree::NodeId;
use solidcore::kernel::Kernel;
use solidcore::math::{Point3, Vec3, BIG_DOUBLE};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `geom.grid` runner.
pub struct Runner;

type P3 = [f64; 3];
type E6 = [f64; 6];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Poly,
    User,
}

impl ::serde::Serialize for Kind {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Kind::Poly => __serializer.serialize_unit_variant("Kind", 0, "poly"),
            Kind::User => __serializer.serialize_unit_variant("Kind", 1, "user"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Kind {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["poly", "user"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "poly" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Kind::Poly)
            }
            "user" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Kind::User)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
struct GridDesc {
    bbox: E6,
    size: [i64; 3],
}

impl ::serde::Serialize for GridDesc {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("GridDesc", 2)?;
        __state.serialize_field("bbox", &self.bbox)?;
        __state.serialize_field("size", &self.size)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for GridDesc {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["bbox", "size"];
        let mut bbox = None;
        let mut size = None;
        for __entry in ::serde::de::fields(__content, "struct GridDesc", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                "size" => ::serde::de::set(&mut size, "size", __value)?,
                _ => {}
            }
        }
        Ok(GridDesc {
            bbox: ::serde::de::required(bbox, "bbox")?,
            size: ::serde::de::required(size, "size")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["bbox", "size"]))
    }
}

#[derive(Debug, Clone)]
enum Op {
    Add {
        kind: Kind,
        obj: i64,
        bbox: E6,
    },
    AddHier {
        surface: bool,
        obj: i64,
        tol: f64,
        bbox: E6,
    },
    Find {
        bbox: E6,
    },
    Address {
        p: P3,
    },
    VoxelBox {
        a: [i64; 3],
    },
    Setup {
        p: P3,
        v: P3,
    },
    Step {
        t: f64,
    },
    Dump,
    Expand {
        h: i64,
    },
    DefineSurface {
        id: i64,
        origin: P3,
        u: P3,
        v: P3,
        domain: [f64; 4],
        spans: [usize; 2],
    },
    AddCachedHier {
        surface: i64,
        tol: f64,
        bbox: E6,
    },
    ExpandCached {
        h: usize,
    },
    AddCachedLeaf {
        surface: i64,
        leaf: usize,
        bbox: E6,
    },
    ObserveCached,
}

impl ::serde::Serialize for Op {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Op::Add { kind, obj, bbox } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"add")?;
                __state.serialize_field("kind", kind)?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("bbox", bbox)?;
                __state.end()
            }
            Op::AddHier { surface, obj, tol, bbox } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 5)?;
                __state.serialize_field("op", &"add_hier")?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("obj", obj)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("bbox", bbox)?;
                __state.end()
            }
            Op::Find { bbox } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"find")?;
                __state.serialize_field("bbox", bbox)?;
                __state.end()
            }
            Op::Address { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"address")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Op::VoxelBox { a } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"voxel_box")?;
                __state.serialize_field("a", a)?;
                __state.end()
            }
            Op::Setup { p, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 3)?;
                __state.serialize_field("op", &"setup")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Op::Step { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"step")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            Op::Dump => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"dump")?;
                __state.end()
            }
            Op::Expand { h } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"expand")?;
                __state.serialize_field("h", h)?;
                __state.end()
            }
            Op::DefineSurface { id, origin, u, v, domain, spans } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 7)?;
                __state.serialize_field("op", &"define_surface")?;
                __state.serialize_field("id", id)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("domain", domain)?;
                __state.serialize_field("spans", spans)?;
                __state.end()
            }
            Op::AddCachedHier { surface, tol, bbox } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"add_cached_hier")?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("bbox", bbox)?;
                __state.end()
            }
            Op::ExpandCached { h } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 2)?;
                __state.serialize_field("op", &"expand_cached")?;
                __state.serialize_field("h", h)?;
                __state.end()
            }
            Op::AddCachedLeaf { surface, leaf, bbox } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 4)?;
                __state.serialize_field("op", &"add_cached_leaf")?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("leaf", leaf)?;
                __state.serialize_field("bbox", bbox)?;
                __state.end()
            }
            Op::ObserveCached => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Op", 1)?;
                __state.serialize_field("op", &"observe_cached")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Op {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["add", "add_hier", "find", "address", "voxel_box", "setup", "step", "dump", "expand", "define_surface", "add_cached_hier", "expand_cached", "add_cached_leaf", "observe_cached"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Op", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "add" => {
                const __FIELDS: &[&str] = &["kind", "obj", "bbox"];
                let mut kind = None;
                let mut obj = None;
                let mut bbox = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Add", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Add {
                    kind: ::serde::de::required(kind, "kind")?,
                    obj: ::serde::de::required(obj, "obj")?,
                    bbox: ::serde::de::required(bbox, "bbox")?,
                })
            }
            "add_hier" => {
                const __FIELDS: &[&str] = &["surface", "obj", "tol", "bbox"];
                let mut surface = None;
                let mut obj = None;
                let mut tol = None;
                let mut bbox = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::AddHier", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "obj" => ::serde::de::set(&mut obj, "obj", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::AddHier {
                    surface: ::serde::de::required(surface, "surface")?,
                    obj: ::serde::de::required(obj, "obj")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    bbox: ::serde::de::required(bbox, "bbox")?,
                })
            }
            "find" => {
                const __FIELDS: &[&str] = &["bbox"];
                let mut bbox = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Find", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Find {
                    bbox: ::serde::de::required(bbox, "bbox")?,
                })
            }
            "address" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Address", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Address {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "voxel_box" => {
                const __FIELDS: &[&str] = &["a"];
                let mut a = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::VoxelBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::VoxelBox {
                    a: ::serde::de::required(a, "a")?,
                })
            }
            "setup" => {
                const __FIELDS: &[&str] = &["p", "v"];
                let mut p = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Setup", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Setup {
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "step" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Step", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Step {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "dump" => Ok(Op::Dump),
            "expand" => {
                const __FIELDS: &[&str] = &["h"];
                let mut h = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::Expand", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "h" => ::serde::de::set(&mut h, "h", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::Expand {
                    h: ::serde::de::required(h, "h")?,
                })
            }
            "define_surface" => {
                const __FIELDS: &[&str] = &["id", "origin", "u", "v", "domain", "spans"];
                let mut id = None;
                let mut origin = None;
                let mut u = None;
                let mut v = None;
                let mut domain = None;
                let mut spans = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::DefineSurface", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "id" => ::serde::de::set(&mut id, "id", __value)?,
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                        "spans" => ::serde::de::set(&mut spans, "spans", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::DefineSurface {
                    id: ::serde::de::required(id, "id")?,
                    origin: ::serde::de::required(origin, "origin")?,
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                    domain: ::serde::de::required(domain, "domain")?,
                    spans: ::serde::de::required(spans, "spans")?,
                })
            }
            "add_cached_hier" => {
                const __FIELDS: &[&str] = &["surface", "tol", "bbox"];
                let mut surface = None;
                let mut tol = None;
                let mut bbox = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::AddCachedHier", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::AddCachedHier {
                    surface: ::serde::de::required(surface, "surface")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    bbox: ::serde::de::required(bbox, "bbox")?,
                })
            }
            "expand_cached" => {
                const __FIELDS: &[&str] = &["h"];
                let mut h = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::ExpandCached", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "h" => ::serde::de::set(&mut h, "h", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::ExpandCached {
                    h: ::serde::de::required(h, "h")?,
                })
            }
            "add_cached_leaf" => {
                const __FIELDS: &[&str] = &["surface", "leaf", "bbox"];
                let mut surface = None;
                let mut leaf = None;
                let mut bbox = None;
                for __entry in ::serde::de::fields(__content, "struct variant Op::AddCachedLeaf", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "leaf" => ::serde::de::set(&mut leaf, "leaf", __value)?,
                        "bbox" => ::serde::de::set(&mut bbox, "bbox", __value)?,
                        _ => {}
                    }
                }
                Ok(Op::AddCachedLeaf {
                    surface: ::serde::de::required(surface, "surface")?,
                    leaf: ::serde::de::required(leaf, "leaf")?,
                    bbox: ::serde::de::required(bbox, "bbox")?,
                })
            }
            "observe_cached" => Ok(Op::ObserveCached),
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    grid: GridDesc,
    ops: Vec<Op>,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 2)?;
        __state.serialize_field("grid", &self.grid)?;
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["grid", "ops"];
        let mut grid = None;
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "grid" => ::serde::de::set(&mut grid, "grid", __value)?,
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            grid: ::serde::de::required(grid, "grid")?,
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["grid", "ops"]))
    }
}

fn ext(e: E6) -> Extent3d {
    Extent3d::from_bounds(e[0], e[1], e[2], e[3], e[4], e[5])
}

fn p3(p: P3) -> Point3 {
    Vec3::new(p[0], p[1], p[2])
}

fn put3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_ext(o: &mut Vec<f64>, e: &Extent3d) {
    put3(o, e.min());
    put3(o, e.max());
}

/// Upstream status of a Rust error.
fn status_of(e: &SolidError) -> i64 {
    match e {
        SolidError::InvalidInput { .. } => 1007,
        err if solidcore::error::upstream_status(err).is_some() => i64::from(solidcore::error::upstream_status(err).unwrap_or(-1)),
        _ => 1001,
    }
}

/// `(type code, object id)` of a grid element.
fn put_elem(o: &mut Vec<i64>, g: &Grid<i64>, id: ElementId) -> solidcore::Result<()> {
    let e = g.element(id)?;
    o.push(e.type_code());
    o.push(match e.item() {
        GridItem::Polygon(n) => n.0 as i64,
        GridItem::User(obj) => obj,
        GridItem::Hierarchy(_) | GridItem::Surface(_) => -2,
    });
    Ok(())
}

fn dump_dda(g: &Grid<i64>, oi: &mut Vec<i64>, of: &mut Vec<f64>) {
    let d = g.dda();
    oi.extend(d.address);
    let next = [d.next_t.x, d.next_t.y, d.next_t.z];
    for (k, n) in next.iter().enumerate() {
        if *n < BIG_DOUBLE {
            oi.push(d.step.get(k).copied().unwrap_or(0));
            oi.push(d.out.get(k).copied().unwrap_or(0));
        }
    }
    put3(of, d.ray_point);
    put3(of, d.ray_vector);
    of.push(d.ray_t);
    put3(of, d.curr_pos);
    put3(of, d.next_t);
    put3(of, d.delta_t);
    put3(of, d.delta_x_vec);
    put3(of, d.delta_y_vec);
    put3(of, d.delta_z_vec);
    for (n, p) in next.iter().zip([d.next_x, d.next_y, d.next_z]) {
        if *n < BIG_DOUBLE {
            put3(of, p);
        }
    }
}

/// Coverage counters of a Rust run (used by the generator test).
#[derive(Debug, Default)]
struct Stats {
    hits: usize,
    multi_hits: usize,
    exits: usize,
    misses: usize,
    errors: usize,
}

fn run_rust(i: &Inputs, st: &mut Stats) -> solidcore::Result<(Vec<i64>, Vec<f64>)> {
    run_rust_controlled(i, st, true, |leaf| leaf)
}

// Unit-local mutation controls are used only by the native integration tests.
// Normal runs always expand and preserve every field. No kernel path is changed.
fn run_rust_controlled(
    i: &Inputs,
    st: &mut Stats,
    expand: bool,
    mut leaf_control: impl FnMut(SurfaceGridElement<i64>) -> SurfaceGridElement<i64>,
) -> solidcore::Result<(Vec<i64>, Vec<f64>)> {
    let size = i.grid.size.map(|s| s as usize);
    let mut g: Grid<i64> = Grid::new(&ext(i.grid.bbox), size)?;
    let mut caches = native::Caches::default();
    let (mut oi, mut of) = (Vec::new(), Vec::new());
    let mut ready = false;
    for op in &i.ops {
        match op {
            Op::Add { kind, obj, bbox } => {
                let src = match kind {
                    Kind::Poly => ElementSource::PolyBrep(NodeId(*obj as usize)),
                    Kind::User => ElementSource::UserData(*obj),
                };
                g.add_element(src, &ext(*bbox))?;
                oi.push(0);
            }
            Op::AddHier {
                surface,
                obj,
                tol,
                bbox,
            } => {
                let h = if *surface {
                    HierarchyElement::new_surface(*obj, *tol)
                } else {
                    HierarchyElement::new(*tol)
                };
                g.add_hierarchy_element(h, &ext(*bbox))?;
                oi.push(0);
            }
            Op::Find { bbox } => {
                let v = g.find_voxels_in_box(&ext(*bbox));
                oi.push(0);
                oi.push(v.len() as i64);
                for a in v {
                    oi.extend(a.map(|x| x as i64));
                }
            }
            Op::Address { p } => {
                let (a, out) = g.voxel_address(p3(*p));
                oi.extend(a.map(|x| x as i64));
                oi.push(i64::from(out));
            }
            Op::VoxelBox { a } => put_ext(&mut of, &g.voxel_bbox(*a)),
            Op::Setup { p, v } => match g.setup_3ddda(p3(*p), p3(*v)) {
                Ok(miss) => {
                    oi.push(0);
                    oi.push(i64::from(miss));
                    st.misses += usize::from(miss);
                    ready = !miss;
                    if ready {
                        dump_dda(&g, &mut oi, &mut of);
                    }
                }
                Err(e @ SolidError::Unported { .. }) => return Err(e),
                Err(e) => {
                    oi.push(status_of(&e));
                    oi.push(0);
                    st.errors += 1;
                    ready = false;
                }
            },
            Op::Step { t } => {
                if !ready {
                    oi.push(-3);
                    continue;
                }
                match g.step_3ddda(*t) {
                    Ok(h) => {
                        st.hits += usize::from(!h.elements.is_empty());
                        st.multi_hits += usize::from(h.elements.len() > 1);
                        st.exits += usize::from(h.exited_grid);
                        oi.push(0);
                        oi.push(i64::from(h.exited_grid));
                        oi.push(h.elements.len() as i64);
                        for id in &h.elements {
                            put_elem(&mut oi, &g, *id)?;
                        }
                        of.extend(&h.min_distances);
                        of.extend(&h.max_distances);
                        if h.exited_grid {
                            ready = false;
                        } else {
                            dump_dda(&g, &mut oi, &mut of);
                        }
                    }
                    Err(e @ SolidError::Unported { .. }) => return Err(e),
                    Err(e) => {
                        oi.push(status_of(&e));
                        ready = false;
                    }
                }
            }
            Op::Dump => dump(&g, &mut oi, &mut of)?,
            Op::Expand { h } => {
                let id = HierarchyId(*h as usize);
                // Match shim operation 9: skip opaque surface labels;
                // real surfaces are expanded with `expand_cached`.
                if g.hierarchy_element(id).is_ok_and(|e| e.surface().is_some()) {
                    oi.push(-2);
                    continue;
                }
                // A base-class element fails before it reads the cache.
                let kernel = Kernel::default();
                let mut cache = native::placeholder_cache(&kernel)?;
                match g.expand_hierarchy(&kernel, id, &mut cache) {
                    Ok(()) => oi.push(0),
                    Err(e @ SolidError::Unported { .. }) => return Err(e),
                    Err(e) => oi.push(status_of(&e)),
                }
            }
            Op::DefineSurface {
                id,
                origin,
                u,
                v,
                domain,
                spans,
            } => {
                caches.define(*id, *origin, *u, *v, *domain, *spans)?;
                oi.push(0);
            }
            Op::AddCachedHier { surface, tol, bbox } => {
                caches.add_hierarchy(&mut g, *surface, *tol, &ext(*bbox))?;
                oi.push(0);
            }
            Op::ExpandCached { h } => {
                if expand {
                    caches.expand(&mut g, HierarchyId(*h), &mut leaf_control)?;
                }
                oi.push(0);
            }
            Op::AddCachedLeaf {
                surface,
                leaf,
                bbox,
            } => {
                caches.add_leaf(&mut g, *surface, *leaf, &ext(*bbox), &mut leaf_control)?;
                oi.push(0);
            }
            Op::ObserveCached => caches.observe(&g, &mut oi, &mut of)?,
        }
    }
    Ok((oi, of))
}

fn dump(g: &Grid<i64>, oi: &mut Vec<i64>, of: &mut Vec<f64>) -> solidcore::Result<()> {
    let [nx, ny, nz] = g.size();
    let mut order: Vec<ElementId> = Vec::new();
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                let v = g.voxel([ix, iy, iz])?;
                match v.grid_elements() {
                    None => oi.push(-1),
                    Some(list) => {
                        oi.push(list.len() as i64);
                        for &id in list {
                            put_elem(oi, g, id)?;
                            if !order.contains(&id) {
                                order.push(id);
                            }
                        }
                    }
                }
                match v.hierarchy_elements() {
                    None => oi.push(-1),
                    Some(list) => {
                        oi.push(list.len() as i64);
                        oi.extend(list.iter().map(|h| h.0 as i64));
                    }
                }
            }
        }
    }
    for id in order {
        put_elem(oi, g, id)?;
        let e = g.element(id)?;
        put3(of, e.sphere_center());
        of.push(e.sphere_radius());
        put_ext(of, e.bounding_box());
    }
    for h in g.hierarchy_elements() {
        let ge = h.grid_element();
        oi.push(ge.type_code());
        oi.push(match ge.item() {
            GridItem::Hierarchy(Some(id)) => id.0 as i64,
            GridItem::Hierarchy(None) => -1,
            _ => -2,
        });
        put3(of, ge.sphere_center());
        of.push(ge.sphere_radius());
        put_ext(of, ge.bounding_box());
    }
    put3(of, g.voxel_size());
    of.push(g.voxel_tolerance());
    oi.push(g.current_mark() as i64);
    Ok(())
}

// ---- generation -------------------------------------------------------

fn at(a: &[f64], k: usize) -> f64 {
    a.get(k).copied().unwrap_or(0.0)
}

fn set(a: &mut [f64], k: usize, v: f64) {
    if let Some(x) = a.get_mut(k) {
        *x = v;
    }
}

struct Gen {
    lo: P3,
    hi: P3,
    size: [i64; 3],
}

impl Gen {
    fn ext_len(&self, k: usize) -> f64 {
        at(&self.hi, k) - at(&self.lo, k)
    }

    fn diag(&self) -> f64 {
        (0..3)
            .map(|k| self.ext_len(k) * self.ext_len(k))
            .sum::<f64>()
            .sqrt()
    }

    fn center(&self) -> P3 {
        [0, 1, 2].map(|k| 0.5 * (at(&self.lo, k) + at(&self.hi, k)))
    }

    /// A point inside the grid box grown by `grow` (fraction of each side).
    fn point_in(&self, rng: &mut Rng, grow: f64) -> P3 {
        [0, 1, 2].map(|k| {
            let e = self.ext_len(k) * grow;
            rng.uniform(at(&self.lo, k) - e, at(&self.hi, k) + e)
        })
    }

    /// A voxel-lattice point (a corner shared by voxels), possibly on the boundary.
    fn lattice_point(&self, rng: &mut Rng) -> P3 {
        [0, 1, 2].map(|k| {
            let n = self.size.get(k).copied().unwrap_or(1);
            let j = rng.range_i64(0, n);
            at(&self.lo, k) + j as f64 * (self.ext_len(k) / n as f64)
        })
    }

    fn rand_box(&self, rng: &mut Rng) -> E6 {
        let c = self.point_in(rng, 0.2);
        let kind = rng.below(20);
        let mut b = [0.0; 6];
        for k in 0..3 {
            let s = match kind {
                0 => 0.0,
                1 => -rng.uniform(0.0, 0.1) * self.ext_len(k),
                _ => rng.uniform(0.0, 0.4) * self.ext_len(k),
            };
            set(&mut b, k, at(&c, k));
            set(&mut b, k + 3, at(&c, k) + s);
        }
        b
    }
}

fn gen_dir(rng: &mut Rng, g: &Gen, start: P3, boxes: &[E6]) -> P3 {
    if !boxes.is_empty() && rng.chance(0.5) {
        let b = boxes
            .get(rng.below(boxes.len() as u64) as usize)
            .copied()
            .unwrap_or_default();
        let t = [0, 1, 2].map(|k| at(&b, k) + rng.unit() * (at(&b, k + 3) - at(&b, k)));
        let d = [t[0] - start[0], t[1] - start[1], t[2] - start[2]];
        if d.iter().any(|x| *x != 0.0) {
            return d;
        }
    }
    match rng.below(10) {
        0 | 1 => {
            let k = rng.below(3) as usize;
            let mut d = [0.0; 3];
            let sign = if rng.chance(0.5) { 1.0 } else { -1.0 };
            set(&mut d, k, sign * rng.uniform(0.1, 3.0));
            d
        }
        2 => {
            let s = |rng: &mut Rng| if rng.chance(0.5) { 1.0 } else { -1.0 };
            [s(rng), s(rng), s(rng)]
        }
        3 => {
            let k = rng.below(3) as usize;
            let mut d = [
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            ];
            set(&mut d, k, 0.0);
            d
        }
        4 if rng.chance(0.3) => [rng.uniform(-1e-7, 1e-7), 0.0, 0.0],
        _ => {
            let t = if rng.chance(0.5) {
                g.point_in(rng, 0.0)
            } else {
                g.lattice_point(rng)
            };
            let d = [t[0] - start[0], t[1] - start[1], t[2] - start[2]];
            if d.iter().all(|x| *x == 0.0) {
                [1.0, 0.5, 0.25]
            } else {
                d
            }
        }
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let scale = *rng.choose(&[1.0, 10.0, 1000.0, 1e-3]).unwrap_or(&1.0);
    let size = [
        rng.range_i64(1, 8),
        rng.range_i64(1, 8),
        rng.range_i64(1, 8),
    ];
    let (lo, hi) = if rng.chance(0.35) {
        let o = rng.choose(&[0.0, -1.0, 2.0]).copied().unwrap_or(0.0) * scale;
        ([o, o, o], size.map(|n| o + n as f64 * scale))
    } else {
        let c = rng.point3(-scale, scale);
        let e = [0, 1, 2].map(|_| rng.uniform(0.2, 2.0) * scale);
        (c, [c[0] + e[0], c[1] + e[1], c[2] + e[2]])
    };
    let g = Gen { lo, hi, size };
    let mut ops = Vec::new();

    let n_elems = rng.range_i64(0, 16);
    let mut boxes = Vec::new();
    for obj in 0..n_elems {
        let kind = if rng.chance(0.5) {
            Kind::Poly
        } else {
            Kind::User
        };
        let bbox = match boxes.last() {
            // a box overlapping the previous one (several hits in one voxel)
            Some(prev) if rng.chance(0.3) => {
                let p: E6 = *prev;
                let j = [0, 1, 2].map(|k| (at(&p, k + 3) - at(&p, k)) * rng.uniform(-0.5, 0.5));
                [
                    p[0] + j[0],
                    p[1] + j[1],
                    p[2] + j[2],
                    p[3] + j[0],
                    p[4] + j[1],
                    p[5] + j[2],
                ]
            }
            _ => g.rand_box(rng),
        };
        boxes.push(bbox);
        ops.push(Op::Add { kind, obj, bbox });
    }
    let n_hier = rng.range_i64(0, 3);
    for h in 0..n_hier {
        ops.push(Op::AddHier {
            surface: rng.chance(0.5),
            obj: 100 + h,
            tol: rng.uniform(0.0, 0.05) * scale,
            bbox: g.rand_box(rng),
        });
    }
    if n_hier > 0 && rng.chance(0.2) {
        // Only base-class elements: a surface element would defer the case.
        ops.push(Op::Expand { h: -1 });
    }
    for _ in 0..rng.range_i64(0, 3) {
        match rng.below(3) {
            0 => ops.push(Op::Find {
                bbox: g.rand_box(rng),
            }),
            1 => {
                let p = if rng.chance(0.3) {
                    g.lattice_point(rng)
                } else {
                    g.point_in(rng, 0.5)
                };
                ops.push(Op::Address { p });
            }
            _ => ops.push(Op::VoxelBox {
                a: size.map(|n| rng.range_i64(-1, n)),
            }),
        }
    }
    if rng.chance(0.3) {
        ops.push(Op::Dump);
    }

    let max_steps = size.iter().sum::<i64>() + 2;
    for _ in 0..rng.range_i64(1, 4) {
        let start = match rng.below(5) {
            0 | 1 => {
                // outside, on a sphere around the grid
                let c = g.center();
                let d = [
                    rng.uniform(-1.0, 1.0),
                    rng.uniform(-1.0, 1.0),
                    rng.uniform(-1.0, 1.0),
                ];
                let r = g.diag() * rng.uniform(0.6, 2.0);
                [c[0] + d[0] * r, c[1] + d[1] * r, c[2] + d[2] * r]
            }
            2 => g.point_in(rng, 0.0),
            3 => g.lattice_point(rng),
            _ => g.point_in(rng, 0.3),
        };
        let v = gen_dir(rng, &g, start, &boxes);
        ops.push(Op::Setup { p: start, v });
        for _ in 0..max_steps {
            let t = if rng.chance(0.8) {
                BIG_DOUBLE
            } else {
                rng.uniform(-0.5, 2.0) * g.diag()
            };
            ops.push(Op::Step { t });
        }
    }
    ops.push(Op::Dump);
    // Resolve the placeholder expand index.
    let mut nh = 0i64;
    let mut base = Vec::new();
    for op in &ops {
        if let Op::AddHier { surface, .. } = op {
            if !surface {
                base.push(nh);
            }
            nh += 1;
        }
    }
    ops.retain_mut(|op| match op {
        Op::Expand { h } => match base.first() {
            Some(b) => {
                *h = *b;
                true
            }
            None => false,
        },
        _ => true,
    });
    Inputs {
        grid: GridDesc {
            bbox: [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]],
            size,
        },
        ops,
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.grid"
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let i: Inputs = case.parse()?;
        match run_rust(&i, &mut Stats::default()) {
            Ok((oi, of)) => Ok(Output::new().ints("ints", oi).values("floats", of)),
            Err(e) => {
                Ok(Output::unported(&e).unwrap_or_else(|| Output::err(format!("rust_error: {e}"))))
            }
        }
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generator_covers_walks() {
        let mut st = Stats::default();
        for k in 0..MIN_GENERATED as u64 {
            let mut rng = Rng::new(k);
            let i = gen_case(&mut rng);
            assert!(run_rust(&i, &mut st).is_ok());
        }
        assert!(st.hits > 300, "{st:?}");
        assert!(st.multi_hits > 80, "{st:?}");
        assert!(st.exits > 300, "{st:?}");
        assert!(st.misses > 20, "{st:?}");
        assert!(st.errors > 5, "{st:?}");
    }
}
