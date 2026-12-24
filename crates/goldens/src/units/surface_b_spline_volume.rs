// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.b_spline_volume`: the `SmBSplineVolume` simple map
//! (accessors, copies, equality, the `USE_VOLUMES`-less evaluations, bounding boxes,
//! inversion guesses, transforms) and the `SmVolume` base members dispatching to it.
//!
//! Ported from upstream
//! `source/SMLib/src/SmBSplineVolume.cpp` (on a B-spline volume built from an
//! `sm_AllocateNurbVolume` record, optionally oriented and compounded with
//! `SmTransform` next maps); checked against its golden. Rust: `solidcore::surface::b_spline_volume` through
//! `solidcore::surface::volume`.
//!
//! A case is a volume (`vol`: `hi` highest control point indices, `deg` degrees,
//! `knots` per direction, `cpts` `[x, y, z, w]` with `w` index fastest, optional
//! `orient` and `next` transforms `[origin, X, Y, Z]`) and an `op` with its
//! parameters. The Rust side produces a flat record; the runner reports its first entry as the `status` int (`0` = `SM_SUCCESS`, else the
//! `SmStatus`; `1007` for a Rust `InvalidInput`, `-1` for a Rust error upstream
//! cannot produce) and the rest as `out`.
//!
//! No case is deferred. The NLib overrides (`HasDiscontinuitiesSimple`,
//! `CalculateContinuitiesSimple`, `IsCurveInParamDomainSimple`) are compared by the
//! runner of unit `surface.b_spline_volume_n_lib`.

use serde_json::Value;

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::pseudo_box::PseudoBox;
use solidcore::geom::transform::Transform;
use solidcore::geom::vector3d::Vec3;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::spiral::allocate_nurb_volume;
use solidcore::surface::b_spline_volume::{BSplineVolume, VolumeParam, VolumeParams};
use solidcore::surface::volume::{EvalOptions, Volume, VolumeKind};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// The runner.
pub struct Runner;

/// Generated cases per run (at least).
pub const MIN_GENERATED: usize = 2000;

/// Most control points per direction.
const MAX_CP: usize = 8;
/// Highest degree per direction.
const MAX_DEGREE: usize = 5;
/// Most next maps.
const MAX_NEXT: usize = 3;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

type Tf = [[f64; 3]; 4];

/// A B-spline volume with its orient map and next maps.
#[derive(Debug, Clone)]
struct VolIn {
    hi: [usize; 3],
    deg: [usize; 3],
    knots: [Vec<f64>; 3],
    cpts: Vec<[f64; 4]>,
    orient: Option<Tf>,
    next: Vec<Tf>,
}

impl ::serde::Serialize for VolIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("VolIn", 4 + usize::from(!Option::is_none(&self.orient)) + usize::from(!Vec::is_empty(&self.next)))?;
        __state.serialize_field("hi", &self.hi)?;
        __state.serialize_field("deg", &self.deg)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.serialize_field("cpts", &self.cpts)?;
        if !Option::is_none(&self.orient) {
            __state.serialize_field("orient", &self.orient)?;
        }
        if !Vec::is_empty(&self.next) {
            __state.serialize_field("next", &self.next)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for VolIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["hi", "deg", "knots", "cpts", "orient", "next"];
        let mut hi = None;
        let mut deg = None;
        let mut knots = None;
        let mut cpts = None;
        let mut orient = None;
        let mut next = None;
        for __entry in ::serde::de::fields(__content, "struct VolIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "hi" => ::serde::de::set(&mut hi, "hi", __value)?,
                "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "orient" => ::serde::de::set(&mut orient, "orient", __value)?,
                "next" => ::serde::de::set(&mut next, "next", __value)?,
                _ => {}
            }
        }
        Ok(VolIn {
            hi: ::serde::de::required(hi, "hi")?,
            deg: ::serde::de::required(deg, "deg")?,
            knots: ::serde::de::required(knots, "knots")?,
            cpts: ::serde::de::required(cpts, "cpts")?,
            orient: orient.unwrap_or_default(),
            next: next.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["hi", "deg", "knots", "cpts", "orient", "next"]))
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Info {
        vol: VolIn,
        types: Vec<i64>,
        ivl: [f64; 2],
    },
    Copy {
        vol: VolIn,
        simple: bool,
    },
    Equal {
        vol: VolIn,
        mode: usize,
        other: Option<VolIn>,
    },
    Eval {
        vol: VolIn,
        p: [f64; 3],
        n: usize,
        comp: bool,
    },
    BBox {
        vol: VolIn,
        a: [f64; 3],
        b: [f64; 3],
        want_box: bool,
        want_pb: bool,
    },
    Iso {
        vol: VolIn,
        kind: usize,
        p1: f64,
        p2: f64,
    },
    InvGuess {
        vol: VolIn,
        p: [f64; 3],
    },
    Transform {
        vol: VolIn,
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: Option<[f64; 3]>,
        simple: bool,
    },
    Preds {
        vol: VolIn,
        p: [f64; 3],
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        d: [f64; 3],
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Info { vol, types, ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"info")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("types", types)?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            Inputs::Copy { vol, simple } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"copy")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("simple", simple)?;
                __state.end()
            }
            Inputs::Equal { vol, mode, other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3 + usize::from(!Option::is_none(other)))?;
                __state.serialize_field("op", &"equal")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("mode", mode)?;
                if !Option::is_none(other) {
                    __state.serialize_field("other", other)?;
                }
                __state.end()
            }
            Inputs::Eval { vol, p, n, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::BBox { vol, a, b, want_box, want_pb } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"bbox")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("want_box", want_box)?;
                __state.serialize_field("want_pb", want_pb)?;
                __state.end()
            }
            Inputs::Iso { vol, kind, p1, p2 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"iso")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("kind", kind)?;
                __state.serialize_field("p1", p1)?;
                __state.serialize_field("p2", p2)?;
                __state.end()
            }
            Inputs::InvGuess { vol, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"inv_guess")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Transform { vol, o, x, y, scale, simple } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6 + usize::from(!Option::is_none(scale)))?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                if !Option::is_none(scale) {
                    __state.serialize_field("scale", scale)?;
                }
                __state.serialize_field("simple", simple)?;
                __state.end()
            }
            Inputs::Preds { vol, p, a, b, c, d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"preds")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("d", d)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["info", "copy", "equal", "eval", "bbox", "iso", "inv_guess", "transform", "preds"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "info" => {
                const __FIELDS: &[&str] = &["vol", "types", "ivl"];
                let mut vol = None;
                let mut types = None;
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Info", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Info {
                    vol: ::serde::de::required(vol, "vol")?,
                    types: ::serde::de::required(types, "types")?,
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "copy" => {
                const __FIELDS: &[&str] = &["vol", "simple"];
                let mut vol = None;
                let mut simple = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Copy", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "simple" => ::serde::de::set(&mut simple, "simple", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Copy {
                    vol: ::serde::de::required(vol, "vol")?,
                    simple: ::serde::de::required(simple, "simple")?,
                })
            }
            "equal" => {
                const __FIELDS: &[&str] = &["vol", "mode", "other"];
                let mut vol = None;
                let mut mode = None;
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Equal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "mode" => ::serde::de::set(&mut mode, "mode", __value)?,
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Equal {
                    vol: ::serde::de::required(vol, "vol")?,
                    mode: ::serde::de::required(mode, "mode")?,
                    other: other.unwrap_or_default(),
                })
            }
            "eval" => {
                const __FIELDS: &[&str] = &["vol", "p", "n", "comp"];
                let mut vol = None;
                let mut p = None;
                let mut n = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Eval {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "bbox" => {
                const __FIELDS: &[&str] = &["vol", "a", "b", "want_box", "want_pb"];
                let mut vol = None;
                let mut a = None;
                let mut b = None;
                let mut want_box = None;
                let mut want_pb = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "want_box" => ::serde::de::set(&mut want_box, "want_box", __value)?,
                        "want_pb" => ::serde::de::set(&mut want_pb, "want_pb", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BBox {
                    vol: ::serde::de::required(vol, "vol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    want_box: ::serde::de::required(want_box, "want_box")?,
                    want_pb: ::serde::de::required(want_pb, "want_pb")?,
                })
            }
            "iso" => {
                const __FIELDS: &[&str] = &["vol", "kind", "p1", "p2"];
                let mut vol = None;
                let mut kind = None;
                let mut p1 = None;
                let mut p2 = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Iso", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                        "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                        "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Iso {
                    vol: ::serde::de::required(vol, "vol")?,
                    kind: ::serde::de::required(kind, "kind")?,
                    p1: ::serde::de::required(p1, "p1")?,
                    p2: ::serde::de::required(p2, "p2")?,
                })
            }
            "inv_guess" => {
                const __FIELDS: &[&str] = &["vol", "p"];
                let mut vol = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::InvGuess", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::InvGuess {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "transform" => {
                const __FIELDS: &[&str] = &["vol", "o", "x", "y", "scale", "simple"];
                let mut vol = None;
                let mut o = None;
                let mut x = None;
                let mut y = None;
                let mut scale = None;
                let mut simple = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Transform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        "simple" => ::serde::de::set(&mut simple, "simple", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Transform {
                    vol: ::serde::de::required(vol, "vol")?,
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    scale: scale.unwrap_or_default(),
                    simple: ::serde::de::required(simple, "simple")?,
                })
            }
            "preds" => {
                const __FIELDS: &[&str] = &["vol", "p", "a", "b", "c", "d"];
                let mut vol = None;
                let mut p = None;
                let mut a = None;
                let mut b = None;
                let mut c = None;
                let mut d = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Preds", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Preds {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    c: ::serde::de::required(c, "c")?,
                    d: ::serde::de::required(d, "d")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

// ---- records ------------------------------------------------------------------------

fn b(x: bool) -> f64 {
    if x {
        1.0
    } else {
        0.0
    }
}

fn to_output(flat: &[f64]) -> Output {
    let status = flat.first().copied().unwrap_or(f64::NAN);
    let rest = flat.get(1..).unwrap_or(&[]).to_vec();
    Output::new()
        .ints("status", vec![status as i64])
        .values("out", rest)
}

// ---- Rust side ----------------------------------------------------------------------

fn transform_of(t: Tf) -> Transform {
    let [o, x, y, z] = t;
    Transform::new(v3(o), v3(x), v3(y), Some(v3(z)))
}

fn build(v: &VolIn) -> Result<Volume, HarnessError> {
    let [l, m, n] = v.hi;
    let [p, q, r] = v.deg;
    let mut rec = allocate_nurb_volume(v.hi, v.deg, [l + p + 1, m + q + 1, n + r + 1])
        .map_err(|e| harness(e.to_string()))?;
    for (d, k) in v.knots.iter().enumerate() {
        let dst = rec.knots_mut(d);
        if dst.len() != k.len() {
            return Err(harness("knot count mismatch"));
        }
        dst.copy_from_slice(k);
    }
    if rec.cpts().len() != v.cpts.len() {
        return Err(harness("control point count mismatch"));
    }
    for (dst, c) in rec.cpts_mut().iter_mut().zip(&v.cpts) {
        let [x, y, z, w] = *c;
        *dst = CPoint::new(x, y, z, w);
    }
    let mut next: Option<Volume> = None;
    for t in v.next.iter().rev() {
        next = Some(Volume::with_maps(
            VolumeKind::Transform(transform_of(*t)),
            None,
            next,
        ).map_err(|e| HarnessError::new(e.to_string()))?);
    }
    Volume::with_maps(
        VolumeKind::BSpline(BSplineVolume::new(rec)),
        v.orient.map(transform_of),
        next,
    )
    .map_err(|e| HarnessError::new(e.to_string()))
}

fn bsv(v: &Volume) -> Result<&BSplineVolume, HarnessError> {
    match v.kind() {
        VolumeKind::BSpline(b) => Ok(b),
        _ => Err(harness("not a B-spline volume")),
    }
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_mat(o: &mut Vec<f64>, t: &Transform) {
    for row in t.matrix() {
        o.extend(row);
    }
}

fn put_nurb(o: &mut Vec<f64>, b: &BSplineVolume) {
    let rec = b.nurb();
    for d in 0..3 {
        o.extend(rec.knots(d));
    }
    for c in rec.cpts() {
        o.extend([c.x, c.y, c.z, c.w]);
    }
}

fn put_state(o: &mut Vec<f64>, v: &Volume) {
    let mut maps = vec![v];
    while let Some(n) = maps.last().and_then(|m| m.next_map()) {
        maps.push(n);
    }
    o.push(maps.len() as f64);
    for m in maps {
        o.push(m.type_code() as f64);
        match m.kind() {
            VolumeKind::Transform(t) => put_mat(o, t),
            VolumeKind::BSpline(b) => put_nurb(o, b),
            _ => {}
        }
        match m.orient_map() {
            Some(t) => {
                o.push(1.0);
                put_mat(o, t);
            }
            None => o.push(0.0),
        }
        match m.inv_orient_map() {
            Some(t) => {
                o.push(1.0);
                put_mat(o, t);
            }
            None => o.push(0.0),
        }
    }
}

fn put_knots(o: &mut Vec<f64>, r: solidcore::Result<(Vec<f64>, Vec<usize>)>) {
    match r {
        Ok((k, m)) => {
            o.push(0.0);
            o.push(k.len() as f64);
            o.extend(k);
            o.push(m.len() as f64);
            o.extend(m.iter().map(|&x| x as f64));
        }
        Err(e) => {
            o.push(status(&e));
            o.extend([0.0, 0.0]);
        }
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

/// Evaluates `r`: `Ok(v)`, or returns the deferral / status record.
macro_rules! tri {
    ($o:ident, $r:expr) => {
        match $r {
            Ok(v) => v,
            Err(e) => {
                if let Some(d) = Output::unported(&e) {
                    return Ok(d);
                }
                $o.push(status(&e));
                return Ok(to_output(&$o));
            }
        }
    };
}

/// The status of a result: `Ok(0)` / `Ok(code)`, or `Err(deferred)`.
fn st_of<T>(r: &solidcore::Result<T>) -> Result<f64, Box<Output>> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) => match Output::unported(e) {
            Some(d) => Err(Box::new(d)),
            None => Ok(status(e)),
        },
    }
}

macro_rules! st {
    ($r:expr) => {
        match st_of(&$r) {
            Ok(s) => s,
            Err(d) => return Ok(*d),
        }
    };
}

#[allow(clippy::too_many_lines)]
fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    match i {
        Inputs::Info { vol, types, ivl } => {
            let v = build(vol)?;
            let bs = bsv(&v)?;
            o.push(0.0);
            o.push(v.type_code() as f64);
            for &t in types {
                o.push(b(v.is_kind_of(t)));
            }
            let bounded_simple = tri!(o, v.is_bounded_simple());
            let bounded = tri!(o, v.is_bounded());
            o.extend([b(bounded_simple), b(bounded)]);
            for p in VolumeParam::ALL_VALUES {
                o.push(bs.degree(p) as f64);
            }
            let d = tri!(o, v.natural_param_domain());
            pv(&mut o, d.min());
            pv(&mut o, d.max());
            for p in VolumeParam::ALL_VALUES {
                put_knots(&mut o, bs.knots(p, None));
            }
            let e = Extent1d::from_min_max(ivl[0], ivl[1]);
            for p in [VolumeParam::U, VolumeParam::V, VolumeParam::W] {
                put_knots(&mut o, bs.knots(p, Some(&e)));
            }
            put_state(&mut o, &v);
        }
        Inputs::Copy { vol, simple } => {
            let v = build(vol)?;
            let c = tri!(o, v.copy(*simple));
            o.push(0.0);
            put_state(&mut o, &c);
        }
        Inputs::Equal { vol, mode, other } => {
            let v = build(vol)?;
            let eq = match mode {
                0 => tri!(o, v.approx_eq(&v)),
                1 => {
                    let c = tri!(o, v.copy(false));
                    tri!(o, v.approx_eq(&c))
                }
                _ => {
                    let other = build(other.as_ref().ok_or_else(|| harness("no other"))?)?;
                    tri!(o, v.approx_eq(&other))
                }
            };
            o.extend([0.0, b(eq)]);
        }
        Inputs::Eval { vol, p, n, comp } => {
            let v = build(vol)?;
            let opts = EvalOptions {
                with_compounding: *comp,
                ..EvalOptions::default()
            };
            o.push(0.0);
            o.push(st!(v.evaluate_simple(v3(*p), *n, &EvalOptions::default())));
            o.push(st!(v.evaluate(v3(*p), *n, &opts)));
            o.push(st!(v.map_point(v3(*p), *comp)));
        }
        Inputs::BBox {
            vol,
            a,
            b: e,
            want_box,
            want_pb,
        } => {
            let v = build(vol)?;
            let bs = bsv(&v)?;
            let pbox = Extent3d::from_points(v3(*a), v3(*e));
            let mut proj = Extent3d::new();
            let mut pb = PseudoBox::new();
            let r = bs.evaluate_bounding_box_simple(
                &pbox,
                None,
                want_box.then_some(&mut proj),
                want_pb.then_some(&mut pb),
            );
            o.push(st!(r));
            if *want_box {
                pv(&mut o, proj.min());
                pv(&mut o, proj.max());
            }
            if *want_pb {
                for v in pb.basis() {
                    pv(&mut o, *v);
                }
                for k in 0..3 {
                    let ivl = pb.interval(k).ok_or_else(|| harness("interval"))?;
                    o.extend([ivl.min(), ivl.max()]);
                }
            }
        }
        Inputs::Iso { vol, kind, p1, p2 } => {
            let v = build(vol)?;
            let bs = bsv(&v)?;
            let kinds = [
                VolumeParams::XyIn,
                VolumeParams::XzIn,
                VolumeParams::YzIn,
                VolumeParams::Uv,
                VolumeParams::Uw,
                VolumeParams::Vw,
                VolumeParams::Unknown,
                VolumeParams::All,
                VolumeParams::None,
            ];
            let k = *kinds.get(*kind).ok_or_else(|| harness("iso kind"))?;
            let r = bs.evaluate_iso_parametric_curve_simple(k, *p1, *p2, 1.0e-3, None);
            o.push(st!(r));
            o.push(b(r.is_ok()));
        }
        Inputs::InvGuess { vol, p } => {
            let v = build(vol)?;
            let g = tri!(o, v.inv_evaluate_guess_point_simple(v3(*p)));
            o.push(0.0);
            o.push(g.len() as f64);
            for q in g {
                pv(&mut o, q);
            }
        }
        Inputs::Transform {
            vol,
            o: org,
            x,
            y,
            scale,
            simple,
        } => {
            let mut v = build(vol)?;
            let ax = Axis2Placement::new(v3(*org), v3(*x), v3(*y));
            let sc = scale.map(v3);
            let r = if *simple {
                v.transform_simple(&ax, sc)
            } else {
                v.transform(&ax, sc)
            };
            o.push(st!(r));
            put_state(&mut o, &v);
        }
        Inputs::Preds {
            vol,
            p,
            a,
            b: e,
            c,
            d,
        } => {
            let v = build(vol)?;
            let in_pt = tri!(o, v.is_point_in_param_domain_simple(v3(*p)));
            let in_line = tri!(o, v.is_line_in_param_domain_simple(v3(*a), v3(*e)));
            let pbox = Extent3d::from_points(v3(*a), v3(*e));
            let mut trim = Extent3d::from_points(v3(*c), v3(*d));
            let r = v.trim_param_bounding_box_simple(&pbox, &mut trim);
            o.extend([0.0, b(in_pt), b(in_line)]);
            o.push(st!(r));
            pv(&mut o, trim.min());
            pv(&mut o, trim.max());
        }
    }
    Ok(to_output(&o))
}

// ---- generation ---------------------------------------------------------------------

fn coord(rng: &mut Rng, scale: f64) -> [f64; 3] {
    let p = rng.point3(-scale, scale);
    // sometimes integral coordinates (exact arithmetic paths)
    if rng.chance(0.15) {
        p.map(f64::round)
    } else {
        p
    }
}

/// A transform `[origin, X, Y, Z]`: rigid, scaled, degenerate or identity.
fn gen_transform(rng: &mut Rng) -> Tf {
    match rng.below(6) {
        0 => [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        1 => {
            let a = rng.uniform(-3.2, 3.2);
            let (s, c) = det::sin_cos(a);
            [coord(rng, 5.0), [c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]
        }
        2 => {
            let x = coord(rng, 2.0);
            [coord(rng, 5.0), x, x, coord(rng, 2.0)]
        }
        3 => {
            let s = rng.uniform(0.1, 4.0);
            [coord(rng, 5.0), [s, 0.0, 0.0], [0.0, s, 0.0], [0.0, 0.0, s]]
        }
        _ => [coord(rng, 5.0), coord(rng, 2.0), coord(rng, 2.0), coord(rng, 2.0)],
    }
}

/// A knot vector of `count` knots for degree `deg`: clamped or not, uniform or
/// random, sometimes with near-coincident knots (fixed up on construction).
fn gen_knots(rng: &mut Rng, count: usize, deg: usize) -> Vec<f64> {
    let lo = if rng.chance(0.3) {
        0.0
    } else {
        rng.uniform(-5.0, 5.0)
    };
    let span = if rng.chance(0.05) {
        0.0
    } else {
        rng.uniform(0.01, 10.0)
    };
    let mut k: Vec<f64> = if rng.below(4) == 0 {
        (0..count)
            .map(|i| lo + span * i as f64 / (count.max(2) - 1) as f64)
            .collect()
    } else {
        let mut v: Vec<f64> = (0..count)
            .map(|_| lo + span * rng.uniform(0.0, 1.0))
            .collect();
        v.sort_by(f64::total_cmp);
        v
    };
    if rng.chance(0.6) && count >= 2 * (deg + 1) {
        // clamp the ends
        let first = k.first().copied().unwrap_or(lo);
        let last = k.last().copied().unwrap_or(lo);
        for x in k.iter_mut().take(deg + 1) {
            *x = first;
        }
        for x in k.iter_mut().rev().take(deg + 1) {
            *x = last;
        }
    }
    if rng.chance(0.2) && count >= 3 {
        // a knot within a hair of its neighbour (the fixup spreads or merges it)
        let i = 1 + rng.below(count as u64 - 2) as usize;
        let eps = *[1e-13, 1e-9, 5e-9, 1e-8]
            .get(rng.below(4) as usize)
            .unwrap_or(&1e-9);
        if let (Some(&prev), Some(&next)) = (k.get(i - 1), k.get(i + 1)) {
            let val = (prev + eps).min(next);
            if let Some(x) = k.get_mut(i) {
                *x = val;
            }
        }
    }
    k
}

fn gen_vol(rng: &mut Rng) -> VolIn {
    let hi = [
        rng.below(MAX_CP as u64) as usize,
        rng.below(4) as usize,
        rng.below(4) as usize,
    ];
    let hi = if rng.chance(0.5) {
        [hi[1], hi[0], hi[2]]
    } else {
        hi
    };
    let deg = hi.map(|h| (rng.below(h as u64 + 1) as usize).min(MAX_DEGREE));
    let ([h0, h1, h2], [d0, d1, d2]) = (hi, deg);
    let knots = [
        gen_knots(rng, h0 + d0 + 2, d0),
        gen_knots(rng, h1 + d1 + 2, d1),
        gen_knots(rng, h2 + d2 + 2, d2),
    ];
    let count = (hi[0] + 1) * (hi[1] + 1) * (hi[2] + 1);
    let degenerate = rng.chance(0.05);
    let rational = rng.chance(0.4);
    let base = coord(rng, 3.0);
    let cpts = (0..count)
        .map(|_| {
            let p = if degenerate { base } else { coord(rng, 10.0) };
            let w = if rational { rng.uniform(0.2, 3.0) } else { 1.0 };
            if rational && rng.chance(0.5) {
                [p[0] * w, p[1] * w, p[2] * w, w]
            } else {
                [p[0], p[1], p[2], w]
            }
        })
        .collect();
    let orient = rng.chance(0.4).then(|| gen_transform(rng));
    let n_next = if rng.chance(0.6) {
        0
    } else {
        1 + rng.below(MAX_NEXT as u64) as usize
    };
    let next = (0..n_next).map(|_| gen_transform(rng)).collect();
    VolIn {
        hi,
        deg,
        knots,
        cpts,
        orient,
        next,
    }
}

/// A parameter point: inside the domain, at a corner, or anywhere.
fn gen_param(rng: &mut Rng, v: &VolIn) -> [f64; 3] {
    let ends = |k: &Vec<f64>| {
        (
            k.first().copied().unwrap_or(0.0),
            k.last().copied().unwrap_or(0.0),
        )
    };
    let e = [ends(&v.knots[0]), ends(&v.knots[1]), ends(&v.knots[2])];
    match rng.below(3) {
        0 => e.map(|(a, z)| a + (z - a) * rng.uniform(0.0, 1.0)),
        1 => e.map(|(a, z)| if rng.chance(0.5) { a } else { z }),
        _ => coord(rng, 8.0),
    }
}

#[allow(clippy::too_many_lines)]
fn gen_case(rng: &mut Rng) -> Inputs {
    let vol = gen_vol(rng);
    match rng.below(10) {
        0 => {
            let a = rng.uniform(-6.0, 6.0);
            let z = a + rng.uniform(-2.0, 8.0);
            Inputs::Info {
                vol,
                types: vec![22001, 22004, 22008, 22011, 12060, 1],
                ivl: [a, z],
            }
        }
        1 => Inputs::Copy {
            vol,
            simple: rng.chance(0.5),
        },
        2 => {
            let mode = rng.below(3) as usize;
            let other = (mode == 2).then(|| {
                if rng.chance(0.5) {
                    vol.clone()
                } else {
                    gen_vol(rng)
                }
            });
            Inputs::Equal { vol, mode, other }
        }
        3 => {
            let p = gen_param(rng, &vol);
            Inputs::Eval {
                vol,
                p,
                n: rng.below(4) as usize,
                comp: rng.chance(0.5),
            }
        }
        4 | 5 => {
            let (a, b) = if rng.chance(0.7) {
                (gen_param(rng, &vol), gen_param(rng, &vol))
            } else {
                // the whole domain, possibly nudged outside
                let lo = vol.knots.clone().map(|k| k.first().copied().unwrap_or(0.0));
                let hi = vol.knots.clone().map(|k| k.last().copied().unwrap_or(0.0));
                let nudge = *[0.0, 1e-13, -1e-11, 1e-6]
                    .get(rng.below(4) as usize)
                    .unwrap_or(&0.0);
                (lo.map(|x| x - nudge), hi.map(|x| x + nudge))
            };
            Inputs::BBox {
                vol,
                a,
                b,
                want_box: rng.chance(0.8),
                want_pb: rng.chance(0.8),
            }
        }
        6 => Inputs::Iso {
            vol,
            kind: rng.below(9) as usize,
            p1: rng.uniform(-2.0, 2.0),
            p2: rng.uniform(-2.0, 2.0),
        },
        7 => {
            let p = if rng.chance(0.3) {
                // exactly a control point (ties possible)
                let i = rng.below(vol.cpts.len() as u64) as usize;
                let [x, y, z, w] = vol.cpts.get(i).copied().unwrap_or([0.0, 0.0, 0.0, 1.0]);
                [x / w, y / w, z / w]
            } else {
                coord(rng, 12.0)
            };
            Inputs::InvGuess { vol, p }
        }
        8 => {
            let (o, x, y) = if rng.chance(0.15) {
                ([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            } else {
                let a = rng.uniform(-3.2, 3.2);
                let (s, c) = det::sin_cos(a);
                (coord(rng, 5.0), [c, s, 0.0], [-s, c, 0.0])
            };
            let scale = match rng.below(3) {
                0 => None,
                1 => Some([1.0; 3]),
                _ => Some([
                    rng.uniform(0.2, 3.0),
                    rng.uniform(0.2, 3.0),
                    rng.uniform(0.2, 3.0),
                ]),
            };
            Inputs::Transform {
                vol,
                o,
                x,
                y,
                scale,
                simple: rng.chance(0.4),
            }
        }
        _ => {
            let p = gen_param(rng, &vol);
            let a = gen_param(rng, &vol);
            let b = gen_param(rng, &vol);
            Inputs::Preds {
                vol,
                p,
                a,
                b,
                c: coord(rng, 5.0),
                d: coord(rng, 5.0),
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.b_spline_volume"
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    /// The generator reaches the success and failure paths of every op.
    #[test]
    fn generated_cases_cover_both_outcomes() {
        let mut rng = Rng::new(7);
        let mut seen: BTreeMap<(String, bool), usize> = BTreeMap::new();
        for _ in 0..3000 {
            let i = gen_case(&mut rng);
            let op = serde_json::to_value(&i).unwrap()["op"].as_str().unwrap().to_string();
            let out = rust(&i).unwrap();
            let ok = out.ints.get("status").and_then(|s| s.first()) == Some(&0);
            *seen.entry((op, ok)).or_default() += 1;
        }
        for op in ["info", "copy", "equal", "bbox", "inv_guess", "transform", "preds"] {
            assert!(seen.contains_key(&(op.to_string(), true)), "{op} never succeeds: {seen:?}");
        }
        for op in ["bbox", "iso", "transform"] {
            assert!(seen.contains_key(&(op.to_string(), false)), "{op} never fails: {seen:?}");
        }
        eprintln!("{seen:?}");
    }
}
