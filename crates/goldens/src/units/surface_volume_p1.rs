// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.volume_p1`: the `SmVolume` base class (compound
//! evaluation through orient and next maps, domain predicates, transforms, copies,
//! equality) and the chain-rule helpers `smvol_Lift*Derivative` / `smvol_ConcatEvals`.
//!
//! Ported from upstream `source/SMLib/src/SmVolume.cpp`; checked against its golden (on
//! chains of plain `SmVolume`, `SmTransform`, default `SmTwistVolume` and default
//! `SmUnbendVolume` maps, each optionally oriented by an `SmTransform`). Rust:
//! `solidcore::surface::volume`.
//!
//! A case is a volume (`vol`: maps `{kind, t, orient}`, kind `0` plain, `1`
//! transform `t = [origin, X, Y, Z]`, `2` twist, `3` unbend) and an `op` with its
//! parameters, or a static op. The Rust side produces a flat record; the runner reports
//! its first entry as the `status` int (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007`
//! for a Rust `InvalidInput`, `-1` for a Rust error upstream cannot produce) and the rest
//! as `out`.
//!
//! Deferred cases: ops reaching an unported callee (none since the unbend volume,
//! unit `surface.unbend_volume`, was wired). The twist and unbend maps are
//! default-constructed (twist period `0`, unbend neutral distance `0`:
//! some of their values are NaN or infinite).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::kernel::Kernel;
use solidcore::curve::curve::p2::Curve;
use solidcore::curve::line::Line;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::geom_utility::p2::ContinuityType;
use solidcore::geom::local_solve_nd::EvalNFunctions;
use solidcore::geom::matrix::Matrix;
use solidcore::geom::transform::Transform;
use solidcore::geom::vector3d::Vec3;
use solidcore::surface::volume::p1::{
    concat_evals, lift_first_derivative, lift_first_derivative_srf, lift_first_derivative_vol,
    lift_second_derivative, lift_second_derivative_srf, lift_second_derivative_vol,
    lift_third_derivative, lift_third_derivative_srf, lift_third_derivative_vol,
    FindPvIntersect,
};
use solidcore::surface::twist_volume::TwistVolume;
use solidcore::surface::unbend_volume::UnbendVolume;
use solidcore::surface::volume::{Discontinuities3d, EvalOptions, Volume, VolumeKind};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// The runner.
pub struct Runner;

/// Generated cases per run (at least).
pub const MIN_GENERATED: usize = 2000;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

/// One map of a volume chain.
#[derive(Debug, Clone)]
struct MapIn {
    /// `0` plain `SmVolume`, `1` `SmTransform`, `2` twist, `3` unbend.
    kind: u8,
    /// The transform `[origin, X, Y, Z]` (kind `1`).
    t: Option<[[f64; 3]; 4]>,
    /// The orient transform `[origin, X, Y, Z]`.
    orient: Option<[[f64; 3]; 4]>,
}

impl ::serde::Serialize for MapIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("MapIn", 1 + usize::from(!Option::is_none(&self.t)) + usize::from(!Option::is_none(&self.orient)))?;
        __state.serialize_field("kind", &self.kind)?;
        if !Option::is_none(&self.t) {
            __state.serialize_field("t", &self.t)?;
        }
        if !Option::is_none(&self.orient) {
            __state.serialize_field("orient", &self.orient)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for MapIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["kind", "t", "orient"];
        let mut kind = None;
        let mut t = None;
        let mut orient = None;
        for __entry in ::serde::de::fields(__content, "struct MapIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                "t" => ::serde::de::set(&mut t, "t", __value)?,
                "orient" => ::serde::de::set(&mut orient, "orient", __value)?,
                _ => {}
            }
        }
        Ok(MapIn {
            kind: ::serde::de::required(kind, "kind")?,
            t: t.unwrap_or_default(),
            orient: orient.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["kind", "t", "orient"]))
    }
}

type Vol = Vec<MapIn>;

#[derive(Debug, Clone)]
enum Inputs {
    Info {
        vol: Vol,
        types: Vec<i64>,
    },
    Bounded {
        vol: Vol,
    },
    Eval {
        vol: Vol,
        p: [f64; 3],
        n: usize,
        left: [bool; 3],
        nz: bool,
        comp: bool,
    },
    Map {
        vol: Vol,
        p: [f64; 3],
        n: usize,
        left: [bool; 3],
        nz: bool,
        comp: bool,
    },
    MapPoint {
        vol: Vol,
        p: [f64; 3],
        comp: bool,
    },
    Orient {
        vol: Vol,
        p: [f64; 3],
        n: usize,
    },
    OrientPoint {
        vol: Vol,
        p: [f64; 3],
    },
    OrientDir {
        vol: Vol,
        p: [f64; 3],
        d: [f64; 3],
        n: usize,
    },
    OrientVector {
        vol: Vol,
        p: [f64; 3],
        d: [f64; 3],
    },
    EvalSimple {
        vol: Vol,
        p: [f64; 3],
        n: usize,
    },
    EvalPointSimple {
        vol: Vol,
        p: [f64; 3],
    },
    Eval1stSimple {
        vol: Vol,
        p: [f64; 3],
        left: [bool; 3],
        nz: bool,
    },
    InvGuess {
        vol: Vol,
        p: [f64; 3],
    },
    SimplePreds {
        vol: Vol,
        p: [f64; 3],
        a: [f64; 3],
        b: [f64; 3],
    },
    PtInInSpace {
        vol: Vol,
        p: [f64; 3],
        comp: bool,
    },
    LineInParam {
        vol: Vol,
        a: [f64; 3],
        b: [f64; 3],
        comp: bool,
    },
    CurveInParam {
        vol: Vol,
        a: [f64; 3],
        b: [f64; 3],
        comp: bool,
    },
    CurveInInSpace {
        vol: Vol,
        a: [f64; 3],
        b: [f64; 3],
        comp: bool,
    },
    Transform {
        vol: Vol,
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: Option<[f64; 3]>,
    },
    TransformSimple {
        vol: Vol,
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: Option<[f64; 3]>,
    },
    AddNext {
        vol: Vol,
        other: Vol,
        copy: bool,
    },
    Copy {
        vol: Vol,
        simple: bool,
    },
    Equal {
        vol: Vol,
        other: Vol,
        self_cmp: bool,
    },
    MakeSimple {
        vol: Vol,
    },
    Refresh {
        vol: Vol,
    },
    TrimBox {
        vol: Vol,
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        d: [f64; 3],
    },
    HasDisc {
        vol: Vol,
    },
    PvEval {
        vol: Vol,
        p: [f64; 3],
        sq: f64,
        x: [f64; 3],
        jac: bool,
    },
    Lift {
        form: usize,
        order: usize,
        vecs: Vec<[f64; 3]>,
    },
    Concat {
        n: usize,
        a: Vec<[f64; 3]>,
        b: Vec<[f64; 3]>,
    },
    Disconts {},
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Info { vol, types } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"info")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("types", types)?;
                __state.end()
            }
            Inputs::Bounded { vol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"bounded")?;
                __state.serialize_field("vol", vol)?;
                __state.end()
            }
            Inputs::Eval { vol, p, n, left, nz, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("left", left)?;
                __state.serialize_field("nz", nz)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::Map { vol, p, n, left, nz, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"map")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("left", left)?;
                __state.serialize_field("nz", nz)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::MapPoint { vol, p, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"map_point")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::Orient { vol, p, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"orient")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Inputs::OrientPoint { vol, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"orient_point")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::OrientDir { vol, p, d, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"orient_dir")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("d", d)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Inputs::OrientVector { vol, p, d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"orient_vector")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("d", d)?;
                __state.end()
            }
            Inputs::EvalSimple { vol, p, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"eval_simple")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Inputs::EvalPointSimple { vol, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"eval_point_simple")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Eval1stSimple { vol, p, left, nz } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"eval1st_simple")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("left", left)?;
                __state.serialize_field("nz", nz)?;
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
            Inputs::SimplePreds { vol, p, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"simple_preds")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::PtInInSpace { vol, p, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"pt_in_in_space")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::LineInParam { vol, a, b, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"line_in_param")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::CurveInParam { vol, a, b, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"curve_in_param")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::CurveInInSpace { vol, a, b, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"curve_in_in_space")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::Transform { vol, o, x, y, scale } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("scale", scale)?;
                __state.end()
            }
            Inputs::TransformSimple { vol, o, x, y, scale } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"transform_simple")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("scale", scale)?;
                __state.end()
            }
            Inputs::AddNext { vol, other, copy } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"add_next")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("other", other)?;
                __state.serialize_field("copy", copy)?;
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
            Inputs::Equal { vol, other, self_cmp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"equal")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("other", other)?;
                __state.serialize_field("self_cmp", self_cmp)?;
                __state.end()
            }
            Inputs::MakeSimple { vol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"make_simple")?;
                __state.serialize_field("vol", vol)?;
                __state.end()
            }
            Inputs::Refresh { vol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"refresh")?;
                __state.serialize_field("vol", vol)?;
                __state.end()
            }
            Inputs::TrimBox { vol, a, b, c, d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"trim_box")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("d", d)?;
                __state.end()
            }
            Inputs::HasDisc { vol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"has_disc")?;
                __state.serialize_field("vol", vol)?;
                __state.end()
            }
            Inputs::PvEval { vol, p, sq, x, jac } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"pv_eval")?;
                __state.serialize_field("vol", vol)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("sq", sq)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("jac", jac)?;
                __state.end()
            }
            Inputs::Lift { form, order, vecs } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"lift")?;
                __state.serialize_field("form", form)?;
                __state.serialize_field("order", order)?;
                __state.serialize_field("vecs", vecs)?;
                __state.end()
            }
            Inputs::Concat { n, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"concat")?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::Disconts {} => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 1)?;
                __state.serialize_field("op", &"disconts")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["info", "bounded", "eval", "map", "map_point", "orient", "orient_point", "orient_dir", "orient_vector", "eval_simple", "eval_point_simple", "eval1st_simple", "inv_guess", "simple_preds", "pt_in_in_space", "line_in_param", "curve_in_param", "curve_in_in_space", "transform", "transform_simple", "add_next", "copy", "equal", "make_simple", "refresh", "trim_box", "has_disc", "pv_eval", "lift", "concat", "disconts"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "info" => {
                const __FIELDS: &[&str] = &["vol", "types"];
                let mut vol = None;
                let mut types = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Info", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Info {
                    vol: ::serde::de::required(vol, "vol")?,
                    types: ::serde::de::required(types, "types")?,
                })
            }
            "bounded" => {
                const __FIELDS: &[&str] = &["vol"];
                let mut vol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Bounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Bounded {
                    vol: ::serde::de::required(vol, "vol")?,
                })
            }
            "eval" => {
                const __FIELDS: &[&str] = &["vol", "p", "n", "left", "nz", "comp"];
                let mut vol = None;
                let mut p = None;
                let mut n = None;
                let mut left = None;
                let mut nz = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "left" => ::serde::de::set(&mut left, "left", __value)?,
                        "nz" => ::serde::de::set(&mut nz, "nz", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Eval {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                    left: ::serde::de::required(left, "left")?,
                    nz: ::serde::de::required(nz, "nz")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "map" => {
                const __FIELDS: &[&str] = &["vol", "p", "n", "left", "nz", "comp"];
                let mut vol = None;
                let mut p = None;
                let mut n = None;
                let mut left = None;
                let mut nz = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Map", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "left" => ::serde::de::set(&mut left, "left", __value)?,
                        "nz" => ::serde::de::set(&mut nz, "nz", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Map {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                    left: ::serde::de::required(left, "left")?,
                    nz: ::serde::de::required(nz, "nz")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "map_point" => {
                const __FIELDS: &[&str] = &["vol", "p", "comp"];
                let mut vol = None;
                let mut p = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MapPoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MapPoint {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "orient" => {
                const __FIELDS: &[&str] = &["vol", "p", "n"];
                let mut vol = None;
                let mut p = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Orient", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Orient {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "orient_point" => {
                const __FIELDS: &[&str] = &["vol", "p"];
                let mut vol = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::OrientPoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::OrientPoint {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "orient_dir" => {
                const __FIELDS: &[&str] = &["vol", "p", "d", "n"];
                let mut vol = None;
                let mut p = None;
                let mut d = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::OrientDir", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::OrientDir {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    d: ::serde::de::required(d, "d")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "orient_vector" => {
                const __FIELDS: &[&str] = &["vol", "p", "d"];
                let mut vol = None;
                let mut p = None;
                let mut d = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::OrientVector", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::OrientVector {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    d: ::serde::de::required(d, "d")?,
                })
            }
            "eval_simple" => {
                const __FIELDS: &[&str] = &["vol", "p", "n"];
                let mut vol = None;
                let mut p = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::EvalSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::EvalSimple {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "eval_point_simple" => {
                const __FIELDS: &[&str] = &["vol", "p"];
                let mut vol = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::EvalPointSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::EvalPointSimple {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "eval1st_simple" => {
                const __FIELDS: &[&str] = &["vol", "p", "left", "nz"];
                let mut vol = None;
                let mut p = None;
                let mut left = None;
                let mut nz = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Eval1stSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "left" => ::serde::de::set(&mut left, "left", __value)?,
                        "nz" => ::serde::de::set(&mut nz, "nz", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Eval1stSimple {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    left: ::serde::de::required(left, "left")?,
                    nz: ::serde::de::required(nz, "nz")?,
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
            "simple_preds" => {
                const __FIELDS: &[&str] = &["vol", "p", "a", "b"];
                let mut vol = None;
                let mut p = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SimplePreds", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SimplePreds {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "pt_in_in_space" => {
                const __FIELDS: &[&str] = &["vol", "p", "comp"];
                let mut vol = None;
                let mut p = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::PtInInSpace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::PtInInSpace {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "line_in_param" => {
                const __FIELDS: &[&str] = &["vol", "a", "b", "comp"];
                let mut vol = None;
                let mut a = None;
                let mut b = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::LineInParam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::LineInParam {
                    vol: ::serde::de::required(vol, "vol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "curve_in_param" => {
                const __FIELDS: &[&str] = &["vol", "a", "b", "comp"];
                let mut vol = None;
                let mut a = None;
                let mut b = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CurveInParam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CurveInParam {
                    vol: ::serde::de::required(vol, "vol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "curve_in_in_space" => {
                const __FIELDS: &[&str] = &["vol", "a", "b", "comp"];
                let mut vol = None;
                let mut a = None;
                let mut b = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CurveInInSpace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CurveInInSpace {
                    vol: ::serde::de::required(vol, "vol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "transform" => {
                const __FIELDS: &[&str] = &["vol", "o", "x", "y", "scale"];
                let mut vol = None;
                let mut o = None;
                let mut x = None;
                let mut y = None;
                let mut scale = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Transform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Transform {
                    vol: ::serde::de::required(vol, "vol")?,
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    scale: scale.unwrap_or_default(),
                })
            }
            "transform_simple" => {
                const __FIELDS: &[&str] = &["vol", "o", "x", "y", "scale"];
                let mut vol = None;
                let mut o = None;
                let mut x = None;
                let mut y = None;
                let mut scale = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::TransformSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::TransformSimple {
                    vol: ::serde::de::required(vol, "vol")?,
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    scale: scale.unwrap_or_default(),
                })
            }
            "add_next" => {
                const __FIELDS: &[&str] = &["vol", "other", "copy"];
                let mut vol = None;
                let mut other = None;
                let mut copy = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::AddNext", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "copy" => ::serde::de::set(&mut copy, "copy", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::AddNext {
                    vol: ::serde::de::required(vol, "vol")?,
                    other: ::serde::de::required(other, "other")?,
                    copy: ::serde::de::required(copy, "copy")?,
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
                const __FIELDS: &[&str] = &["vol", "other", "self_cmp"];
                let mut vol = None;
                let mut other = None;
                let mut self_cmp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Equal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "self_cmp" => ::serde::de::set(&mut self_cmp, "self_cmp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Equal {
                    vol: ::serde::de::required(vol, "vol")?,
                    other: ::serde::de::required(other, "other")?,
                    self_cmp: self_cmp.unwrap_or_default(),
                })
            }
            "make_simple" => {
                const __FIELDS: &[&str] = &["vol"];
                let mut vol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MakeSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MakeSimple {
                    vol: ::serde::de::required(vol, "vol")?,
                })
            }
            "refresh" => {
                const __FIELDS: &[&str] = &["vol"];
                let mut vol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Refresh", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Refresh {
                    vol: ::serde::de::required(vol, "vol")?,
                })
            }
            "trim_box" => {
                const __FIELDS: &[&str] = &["vol", "a", "b", "c", "d"];
                let mut vol = None;
                let mut a = None;
                let mut b = None;
                let mut c = None;
                let mut d = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::TrimBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::TrimBox {
                    vol: ::serde::de::required(vol, "vol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    c: ::serde::de::required(c, "c")?,
                    d: ::serde::de::required(d, "d")?,
                })
            }
            "has_disc" => {
                const __FIELDS: &[&str] = &["vol"];
                let mut vol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::HasDisc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::HasDisc {
                    vol: ::serde::de::required(vol, "vol")?,
                })
            }
            "pv_eval" => {
                const __FIELDS: &[&str] = &["vol", "p", "sq", "x", "jac"];
                let mut vol = None;
                let mut p = None;
                let mut sq = None;
                let mut x = None;
                let mut jac = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::PvEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vol" => ::serde::de::set(&mut vol, "vol", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "sq" => ::serde::de::set(&mut sq, "sq", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "jac" => ::serde::de::set(&mut jac, "jac", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::PvEval {
                    vol: ::serde::de::required(vol, "vol")?,
                    p: ::serde::de::required(p, "p")?,
                    sq: ::serde::de::required(sq, "sq")?,
                    x: ::serde::de::required(x, "x")?,
                    jac: ::serde::de::required(jac, "jac")?,
                })
            }
            "lift" => {
                const __FIELDS: &[&str] = &["form", "order", "vecs"];
                let mut form = None;
                let mut order = None;
                let mut vecs = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Lift", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "form" => ::serde::de::set(&mut form, "form", __value)?,
                        "order" => ::serde::de::set(&mut order, "order", __value)?,
                        "vecs" => ::serde::de::set(&mut vecs, "vecs", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Lift {
                    form: ::serde::de::required(form, "form")?,
                    order: ::serde::de::required(order, "order")?,
                    vecs: ::serde::de::required(vecs, "vecs")?,
                })
            }
            "concat" => {
                const __FIELDS: &[&str] = &["n", "a", "b"];
                let mut n = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Concat", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Concat {
                    n: ::serde::de::required(n, "n")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "disconts" => {
                const __FIELDS: &[&str] = &[];
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Disconts", __FIELDS)? {
                    __entry?;
                }
                Ok(Inputs::Disconts {})
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Inputs {
    fn vol(&self) -> Option<&Vol> {
        match self {
            Self::Info { vol, .. }
            | Self::Bounded { vol }
            | Self::Eval { vol, .. }
            | Self::Map { vol, .. }
            | Self::MapPoint { vol, .. }
            | Self::Orient { vol, .. }
            | Self::OrientPoint { vol, .. }
            | Self::OrientDir { vol, .. }
            | Self::OrientVector { vol, .. }
            | Self::EvalSimple { vol, .. }
            | Self::EvalPointSimple { vol, .. }
            | Self::Eval1stSimple { vol, .. }
            | Self::InvGuess { vol, .. }
            | Self::SimplePreds { vol, .. }
            | Self::PtInInSpace { vol, .. }
            | Self::LineInParam { vol, .. }
            | Self::CurveInParam { vol, .. }
            | Self::CurveInInSpace { vol, .. }
            | Self::Transform { vol, .. }
            | Self::TransformSimple { vol, .. }
            | Self::AddNext { vol, .. }
            | Self::Copy { vol, .. }
            | Self::Equal { vol, .. }
            | Self::MakeSimple { vol }
            | Self::Refresh { vol }
            | Self::TrimBox { vol, .. }
            | Self::HasDisc { vol }
            | Self::PvEval { vol, .. } => Some(vol),
            Self::Lift { .. } | Self::Concat { .. } | Self::Disconts {} => None,
        }
    }
}

// ---- C++ side -----------------------------------------------------------------------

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

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

fn transform_of(t: [[f64; 3]; 4]) -> Transform {
    let [o, x, y, z] = t;
    Transform::new(v3(o), v3(x), v3(y), Some(v3(z)))
}

fn build(v: &Vol) -> Result<Volume, HarnessError> {
    let mut next: Option<Volume> = None;
    for m in v.iter().rev() {
        let kind = match m.kind {
            0 => VolumeKind::Base,
            1 => VolumeKind::Transform(transform_of(
                m.t.ok_or_else(|| harness("transform map without t"))?,
            )),
            2 => VolumeKind::Twist(TwistVolume::new()),
            3 => VolumeKind::Unbend(UnbendVolume::new()),
            k => return Err(harness(format!("bad map kind {k}"))),
        };
        next = Some(
            Volume::with_maps(kind, m.orient.map(transform_of), next)
                .map_err(|e| harness(e.to_string()))?,
        );
    }
    next.ok_or_else(|| harness("volume without maps"))
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn pvs(o: &mut Vec<f64>, vs: impl IntoIterator<Item = Vec3>) {
    for v in vs {
        pv(o, v);
    }
}

fn put_mat(o: &mut Vec<f64>, t: &Transform) {
    for row in t.matrix() {
        o.extend(row);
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
        if let VolumeKind::Transform(t) = m.kind() {
            put_mat(o, t);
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

fn cont(c: ContinuityType) -> f64 {
    f64::from(c as i32)
}

fn put_disc(o: &mut Vec<f64>, d: &Discontinuities3d) {
    o.extend([b(d.has_discontinuities), cont(d.min_continuity)]);
    for dir in [&d.u, &d.v, &d.w] {
        o.extend([
            b(dir.unaligned),
            cont(dir.min_cont),
            dir.params.len() as f64,
            dir.conts.len() as f64,
        ]);
    }
}

fn str_codes(o: &mut Vec<f64>, s: &str) {
    o.extend(s.chars().map(|c| f64::from(u32::from(c))));
    o.push(-1.0);
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        err if solidcore::error::upstream_status(err).is_some() => f64::from(solidcore::error::upstream_status(err).unwrap_or(-1)),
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

/// The status of a result whose failure still has outputs: `Ok(0)` / `Ok(code)`, or
/// `Err(deferred)`.
fn st_of<T>(r: &solidcore::Result<T>) -> Result<f64, Box<Output>> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) => match Output::unported(e) {
            Some(d) => Err(Box::new(d)),
            None => Ok(status(e)),
        },
    }
}

fn line(a: [f64; 3], e: [f64; 3]) -> Curve {
    Curve::from(Line::from_points(v3(a), v3(e), 3))
}

fn take<const N: usize>(it: &mut impl Iterator<Item = Vec3>) -> Result<[Vec3; N], HarnessError> {
    let mut out = [Vec3::ZERO; N];
    for slot in &mut out {
        *slot = it.next().ok_or_else(|| harness("lift input too short"))?;
    }
    Ok(out)
}

fn rust_lift(form: usize, order: usize, vecs: &[[f64; 3]]) -> Result<Vec<Vec3>, HarnessError> {
    let mut it = vecs.iter().map(|&p| v3(p));
    let it = &mut it;
    Ok(match (form, order) {
        (0, 1) => {
            let [c] = take::<1>(it)?;
            vec![lift_first_derivative(c, take(it)?)]
        }
        (0, 2) => vec![lift_second_derivative(take(it)?, take(it)?, take(it)?)],
        (0, _) => vec![lift_third_derivative(
            take(it)?,
            take(it)?,
            take(it)?,
            take(it)?,
        )],
        (1, 1) => lift_first_derivative_srf(take(it)?, take(it)?).to_vec(),
        (1, 2) => {
            let s1 = take(it)?;
            let s2 = take(it)?;
            lift_second_derivative_srf(s1, s2, take(it)?, take(it)?).to_vec()
        }
        (1, _) => {
            let s1 = take(it)?;
            let s2 = take(it)?;
            let s3 = take(it)?;
            let d1 = take(it)?;
            let d2 = take(it)?;
            lift_third_derivative_srf(s1, s2, s3, d1, d2, take(it)?).to_vec()
        }
        (_, 1) => lift_first_derivative_vol(take(it)?, take(it)?).to_vec(),
        (_, 2) => {
            let f1 = take(it)?;
            let f2 = take(it)?;
            lift_second_derivative_vol(f1, f2, take(it)?, take(it)?).to_vec()
        }
        _ => {
            let f1 = take(it)?;
            let f2 = take(it)?;
            let f3 = take(it)?;
            let d1 = take(it)?;
            let d2 = take(it)?;
            lift_third_derivative_vol(f1, f2, f3, d1, d2, take(it)?).to_vec()
        }
    })
}

fn opts(left: [bool; 3], nz: bool, comp: bool) -> EvalOptions {
    EvalOptions {
        from_left: left,
        non_zero_tangents: nz,
        do_zero_sampling: true,
        with_compounding: comp,
    }
}

#[allow(clippy::too_many_lines)]
fn rust(k: &Kernel, i: &Inputs) -> Result<Output, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    match i {
        Inputs::Lift { form, order, vecs } => {
            o.push(0.0);
            pvs(&mut o, rust_lift(*form, *order, vecs)?);
            return Ok(to_output(&o));
        }
        Inputs::Concat { n, a, b: e } => {
            let a: Vec<Vec3> = a.iter().map(|&p| v3(p)).collect();
            let e: Vec<Vec3> = e.iter().map(|&p| v3(p)).collect();
            let c = tri!(o, concat_evals(*n, &a, &e));
            o.push(0.0);
            pvs(&mut o, c);
            return Ok(to_output(&o));
        }
        Inputs::Disconts {} => {
            o.push(0.0);
            let mut d = Discontinuities3d::new();
            put_disc(&mut o, &d);
            d.set_unaligned();
            put_disc(&mut o, &d);
            d.init();
            put_disc(&mut o, &d);
            return Ok(to_output(&o));
        }
        _ => {}
    }
    let vol = i.vol().ok_or_else(|| harness("volume op without vol"))?;
    let mut v = build(vol)?;
    match i {
        Inputs::Info { types, .. } => {
            o.push(0.0);
            o.push(v.type_code() as f64);
            str_codes(&mut o, v.type_string());
            str_codes(&mut o, v.class_string());
            for &t in types {
                o.push(b(v.is_kind_of(t)));
            }
            o.push(v.last_map().map_or(-1.0, |m| m.type_code() as f64));
            pv(&mut o, v.orient_origin());
            pv(&mut o, v.orient_x_axis());
            pv(&mut o, v.orient_y_axis());
            pv(&mut o, v.orient_z_axis());
            put_state(&mut o, &v);
        }
        Inputs::Bounded { .. } => {
            let simple = tri!(o, v.is_bounded_simple());
            let bounded = tri!(o, v.is_bounded());
            let d = tri!(o, v.natural_param_domain());
            o.extend([0.0, b(simple), b(bounded)]);
            pv(&mut o, d.min());
            pv(&mut o, d.max());
        }
        Inputs::Eval {
            p,
            n,
            left,
            nz,
            comp,
            ..
        } => {
            let d = tri!(o, v.evaluate(v3(*p), *n, &opts(*left, *nz, *comp)));
            o.push(0.0);
            pvs(&mut o, d);
        }
        Inputs::Map {
            p,
            n,
            left,
            nz,
            comp,
            ..
        } => {
            let d = tri!(o, v.map(v3(*p), *n, &opts(*left, *nz, *comp)));
            o.push(0.0);
            pvs(&mut o, d);
        }
        Inputs::MapPoint { p, comp, .. } => {
            let q = tri!(o, v.map_point(v3(*p), *comp));
            o.push(0.0);
            pv(&mut o, q);
        }
        Inputs::Orient { p, n, .. } => {
            let d = tri!(o, v.orient(v3(*p), *n, [true; 3], true, true));
            o.push(0.0);
            pvs(&mut o, d);
        }
        Inputs::OrientPoint { p, .. } => {
            let q = tri!(o, v.orient_point(v3(*p)));
            o.push(0.0);
            pv(&mut o, q);
        }
        Inputs::OrientDir { p, d, n, .. } => {
            let r = tri!(o, v.orient_directional_derivs(v3(*p), v3(*d), *n, [true; 3]));
            o.push(0.0);
            pvs(&mut o, r.into_iter().take(n + 1));
        }
        Inputs::OrientVector { p, d, .. } => {
            let r = tri!(o, v.orient_vector(v3(*p), v3(*d), [true; 3]));
            o.push(0.0);
            pv(&mut o, r);
        }
        Inputs::EvalSimple { p, n, .. } => {
            let d = tri!(o, v.evaluate_simple(v3(*p), *n, &EvalOptions::default()));
            o.push(0.0);
            pvs(&mut o, d);
        }
        Inputs::EvalPointSimple { p, .. } => {
            let q = tri!(o, v.evaluate_point_simple(v3(*p)));
            o.push(0.0);
            pv(&mut o, q);
        }
        Inputs::Eval1stSimple { p, left, nz, .. } => {
            let d = tri!(o, v.evaluate_1st_derivatives_simple(v3(*p), *left, *nz));
            o.push(0.0);
            pvs(&mut o, d);
        }
        Inputs::InvGuess { p, .. } => {
            let g = tri!(o, v.inv_evaluate_guess_point_simple(v3(*p)));
            o.push(0.0);
            o.push(g.len() as f64);
            pvs(&mut o, g);
        }
        Inputs::SimplePreds { p, a, b: e, .. } => {
            let pt = tri!(o, v.is_point_in_param_domain_simple(v3(*p)));
            let ln = tri!(o, v.is_line_in_param_domain_simple(v3(*a), v3(*e)));
            let cv = tri!(o, v.is_curve_in_param_domain_simple(&Kernel::default(), &line(*a, *e)));
            o.extend([0.0, b(pt), b(ln), b(cv)]);
        }
        Inputs::PtInInSpace { p, comp, .. } => {
            let (is_in, q) = tri!(o, v.is_point_in_in_space_domain(v3(*p), *comp));
            o.extend([0.0, b(is_in)]);
            pv(&mut o, q);
        }
        Inputs::LineInParam { a, b: e, comp, .. } => {
            let r = tri!(o, v.is_line_in_param_domain(&Kernel::default(), v3(*a), v3(*e), *comp));
            o.extend([0.0, b(r)]);
        }
        Inputs::CurveInParam { a, b: e, comp, .. } => {
            let r = tri!(o, v.is_curve_in_param_domain(&Kernel::default(), &line(*a, *e), *comp));
            o.extend([0.0, b(r)]);
        }
        Inputs::CurveInInSpace { a, b: e, comp, .. } => {
            let r = tri!(o, v.is_curve_in_in_space_domain(&Kernel::default(), &line(*a, *e), *comp));
            o.extend([0.0, b(r)]);
        }
        Inputs::Transform {
            o: org, x, y, scale, ..
        }
        | Inputs::TransformSimple {
            o: org, x, y, scale, ..
        } => {
            let ax = Axis2Placement::new(v3(*org), v3(*x), v3(*y));
            let r = if matches!(i, Inputs::Transform { .. }) {
                v.transform(&ax, scale.map(v3))
            } else {
                v.transform_simple(&ax, scale.map(v3))
            };
            o.push(match st_of(&r) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            });
            put_state(&mut o, &v);
        }
        Inputs::AddNext { other, copy, .. } => {
            let other = build(other)?;
            let r = v.add_next_map(other, if *copy { 1 } else { 2 });
            o.push(match st_of(&r) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            });
            put_state(&mut o, &v);
        }
        Inputs::Copy { simple, .. } => {
            let c = tri!(o, v.copy(*simple));
            o.push(0.0);
            put_state(&mut o, &c);
        }
        Inputs::Equal {
            other, self_cmp, ..
        } => {
            let other = build(other)?;
            let r = if *self_cmp {
                tri!(o, v.approx_eq(&v))
            } else {
                tri!(o, v.approx_eq(&other))
            };
            o.extend([0.0, b(r)]);
        }
        Inputs::MakeSimple { .. } => {
            v.make_map_simple();
            o.push(0.0);
            put_state(&mut o, &v);
        }
        Inputs::Refresh { .. } => {
            let r = v.refresh_inv_orient_map();
            o.push(match st_of(&r) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            });
            put_state(&mut o, &v);
        }
        Inputs::TrimBox {
            a, b: e, c, d, ..
        } => {
            let bx = Extent3d::from_points(v3(*a), v3(*e));
            let mut trim = Extent3d::from_points(v3(*c), v3(*d));
            let r = v.trim_param_bounding_box_simple(&bx, &mut trim);
            o.push(match st_of(&r) {
                Ok(s) => s,
                Err(dd) => return Ok(*dd),
            });
            pv(&mut o, trim.min());
            pv(&mut o, trim.max());
        }
        Inputs::HasDisc { .. } => {
            let mut d = Discontinuities3d::new();
            d.set_unaligned();
            let r = tri!(o, v.has_discontinuities_simple(k, Some(&mut d), true));
            o.extend([0.0, b(r)]);
            put_disc(&mut o, &d);
        }
        Inputs::PvEval {
            p, sq, x, jac, ..
        } => {
            let mut e = FindPvIntersect::new(v3(*p), &v, *sq);
            let mut f = [0.0; 3];
            let mut m = Matrix::new(3, 3);
            let found = tri!(o, e.evaluate(x, &mut f, if *jac { Some(&mut m) } else { None }));
            o.extend([0.0, b(found)]);
            o.extend(f);
            if *jac {
                for r in 0..3 {
                    for c in 0..3 {
                        o.push(m.at(r, c).map_err(|e| harness(e.to_string()))?);
                    }
                }
            }
        }
        Inputs::Lift { .. } | Inputs::Concat { .. } | Inputs::Disconts {} => {}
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

/// A transform `[origin, X, Y, Z]`: rigid, scaled, sheared, degenerate or identity.
fn gen_transform(rng: &mut Rng) -> [[f64; 3]; 4] {
    match rng.below(8) {
        0 => [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        1 => {
            // rotation about z by a random angle, translated
            let a = rng.uniform(-3.2, 3.2);
            let (s, c) = det::sin_cos(a);
            [coord(rng, 5.0), [c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]
        }
        2 => {
            // singular: a zero or repeated axis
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

fn gen_map(rng: &mut Rng, allow_unported: bool) -> MapIn {
    let roll = rng.below(20);
    let kind = if roll < 15 {
        1
    } else if roll < 18 || !allow_unported {
        0
    } else if roll == 18 {
        2
    } else {
        3
    };
    MapIn {
        kind,
        t: (kind == 1).then(|| gen_transform(rng)),
        orient: rng.chance(0.5).then(|| gen_transform(rng)),
    }
}

fn gen_vol(rng: &mut Rng) -> Vol {
    let n = 1 + rng.below(4) as usize;
    // unported kinds only now and then (they defer)
    let allow = rng.chance(0.1);
    (0..n).map(|_| gen_map(rng, allow)).collect()
}

fn gen_left(rng: &mut Rng) -> [bool; 3] {
    [rng.chance(0.5), rng.chance(0.5), rng.chance(0.5)]
}

fn gen_n(rng: &mut Rng) -> usize {
    // mostly 0..=3, sometimes the unsupported 4 and 5
    if rng.chance(0.1) {
        4 + rng.below(2) as usize
    } else {
        rng.below(4) as usize
    }
}

#[allow(clippy::too_many_lines)]
fn gen_case(rng: &mut Rng) -> Inputs {
    let vol = gen_vol(rng);
    let p = coord(rng, 10.0);
    match rng.below(31) {
        0 => Inputs::Info {
            vol,
            types: vec![22001, 22008, 22011, 22010, 12060, 11001, 1, 22004],
        },
        1 => Inputs::Bounded { vol },
        2..=5 => Inputs::Eval {
            vol,
            p,
            n: gen_n(rng),
            left: gen_left(rng),
            nz: rng.chance(0.5),
            comp: rng.chance(0.8),
        },
        6..=9 => Inputs::Map {
            vol,
            p,
            n: gen_n(rng),
            left: gen_left(rng),
            nz: rng.chance(0.5),
            comp: rng.chance(0.8),
        },
        10 => Inputs::MapPoint {
            vol,
            p,
            comp: rng.chance(0.8),
        },
        11 => Inputs::Orient {
            vol,
            p,
            n: rng.below(6) as usize,
        },
        12 => Inputs::OrientPoint { vol, p },
        13 => Inputs::OrientDir {
            vol,
            p,
            d: if rng.chance(0.1) {
                [0.0; 3]
            } else {
                coord(rng, 2.0)
            },
            n: gen_n(rng),
        },
        14 => Inputs::OrientVector {
            vol,
            p,
            d: coord(rng, 2.0),
        },
        15 => Inputs::EvalSimple {
            vol,
            p,
            n: rng.below(6) as usize,
        },
        16 => Inputs::EvalPointSimple { vol, p },
        17 => Inputs::Eval1stSimple {
            vol,
            p,
            left: gen_left(rng),
            nz: rng.chance(0.5),
        },
        18 => Inputs::InvGuess { vol, p },
        19 => Inputs::SimplePreds {
            vol,
            p,
            a: coord(rng, 10.0),
            b: coord(rng, 10.0),
        },
        20 => Inputs::PtInInSpace {
            vol,
            p,
            comp: rng.chance(0.5),
        },
        21 => Inputs::LineInParam {
            vol,
            a: p,
            b: coord(rng, 10.0),
            comp: rng.chance(0.8),
        },
        22 => Inputs::CurveInParam {
            vol,
            a: p,
            b: coord(rng, 10.0),
            comp: rng.chance(0.8),
        },
        23 => Inputs::CurveInInSpace {
            vol,
            a: p,
            b: coord(rng, 10.0),
            comp: rng.chance(0.8),
        },
        24 | 25 => {
            let identity = rng.chance(0.15);
            let (o, x, y) = if identity {
                ([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            } else {
                (coord(rng, 5.0), coord(rng, 2.0), coord(rng, 2.0))
            };
            let scale = rng.chance(0.4).then(|| {
                if rng.chance(0.3) {
                    [1.0, 1.0, 1.0]
                } else {
                    [rng.uniform(0.2, 3.0), rng.uniform(0.2, 3.0), rng.uniform(0.2, 3.0)]
                }
            });
            if rng.chance(0.75) {
                Inputs::Transform {
                    vol,
                    o,
                    x,
                    y,
                    scale,
                }
            } else {
                Inputs::TransformSimple {
                    vol,
                    o,
                    x,
                    y,
                    scale,
                }
            }
        }
        26 => Inputs::AddNext {
            vol,
            other: gen_vol(rng),
            copy: rng.chance(0.5),
        },
        27 => Inputs::Copy {
            vol,
            simple: rng.chance(0.5),
        },
        28 => {
            let other = if rng.chance(0.4) {
                vol.clone()
            } else {
                gen_vol(rng)
            };
            Inputs::Equal {
                vol,
                other,
                self_cmp: rng.chance(0.1),
            }
        }
        29 => match rng.below(4) {
            0 => Inputs::MakeSimple { vol },
            1 => Inputs::HasDisc { vol },
            2 => {
                let mut vol = vol;
                if let Some(head) = vol.first_mut() {
                    head.orient.get_or_insert_with(|| gen_transform(rng));
                }
                Inputs::Refresh { vol }
            }
            _ => Inputs::TrimBox {
                vol,
                a: coord(rng, 5.0),
                b: coord(rng, 5.0),
                c: coord(rng, 5.0),
                d: coord(rng, 5.0),
            },
        },
        _ => match rng.below(4) {
            0 => {
                let n = rng.below(4) as usize;
                let size = (n + 1) * (n + 1) * (n + 1);
                Inputs::Concat {
                    n,
                    a: (0..size).map(|_| coord(rng, 3.0)).collect(),
                    b: (0..size).map(|_| coord(rng, 3.0)).collect(),
                }
            }
            1 => {
                let form = rng.below(3) as usize;
                let order = 1 + rng.below(3) as usize;
                let first: usize = match form {
                    0 => order,
                    1 => [2, 3, 4].iter().take(order).sum(),
                    _ => [3, 6, 10].iter().take(order).sum(),
                };
                let second: usize = [3, 6, 10].iter().take(order).sum();
                Inputs::Lift {
                    form,
                    order,
                    vecs: (0..first + second).map(|_| coord(rng, 3.0)).collect(),
                }
            }
            _ => Inputs::PvEval {
                vol,
                p,
                sq: if rng.chance(0.3) { 1e6 } else { 1e-20 },
                x: coord(rng, 5.0),
                jac: rng.chance(0.7),
            },
        },
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.volume_p1"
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
        let k = &Kernel::default();
        rust(k, &case.parse()?)
    }
}

#[cfg(test)]
mod chain_rule_composition_tests {
    use super::*;

    /// The 12 kernel-free rows WR-45's retirement moves in this unit.
    const MOVED: [&str; 12] = [
        "concat_n3",
        "gen0075",
        "gen0320",
        "gen0407",
        "gen0436",
        "gen0770",
        "gen0868",
        "gen1134",
        "gen1151",
        "lift_f1_o3",
        "lift_f2_o3",
        "lift_f2_o3_axes",
    ];

    /// A polynomial in up to three variables truncated above total degree 3: the
    /// coefficient of `u^a v^b w^c` for each exponent with `a + b + c <= 3`.
    type Poly = Vec<([usize; 3], f64)>;

    fn exponents(nvars: usize) -> Vec<[usize; 3]> {
        let mut out = Vec::new();
        for a in 0..=3 {
            for b in 0..=3 - a {
                for c in 0..=3 - a - b {
                    let e = [a, b, c];
                    if e.iter().skip(nvars).all(|&x| x == 0) {
                        out.push(e);
                    }
                }
            }
        }
        out
    }

    fn coef(p: &Poly, e: [usize; 3]) -> f64 {
        p.iter().find(|(x, _)| *x == e).map_or(0.0, |(_, c)| *c)
    }

    fn mul(p: &Poly, q: &Poly, nvars: usize) -> Poly {
        exponents(nvars)
            .into_iter()
            .map(|e| {
                let mut s = 0.0;
                for (x, a) in p {
                    for (y, b) in q {
                        if (0..3).all(|i| x[i] + y[i] == e[i]) {
                            s += a * b;
                        }
                    }
                }
                (e, s)
            })
            .collect()
    }

    fn fact(n: usize) -> f64 {
        (1..=n).product::<usize>() as f64
    }

    /// The multi-indices of order `k` over `nvars` variables in the kernel's list
    /// order (sorted index strings: `xx, xy, xz, yy, yz, zz`; `uuv` before `uvv`), as
    /// exponent vectors.
    fn multi(nvars: usize, k: usize) -> Vec<[usize; 3]> {
        fn rec(nvars: usize, k: usize, from: usize, cur: &mut Vec<usize>, out: &mut Vec<[usize; 3]>) {
            if cur.len() == k {
                let mut e = [0; 3];
                for &i in cur.iter() {
                    e[i] += 1;
                }
                out.push(e);
                return;
            }
            for i in from..nvars {
                cur.push(i);
                rec(nvars, k, i, cur, out);
                cur.pop();
            }
        }
        let mut out = Vec::new();
        rec(nvars, k, 0, &mut Vec::new(), &mut out);
        out
    }

    /// The order-`k` partials, in the kernel's list order, of the outer map composed
    /// with the inner one: `G = sum over |beta| = 1..=order of D_beta delta^beta / beta!`,
    /// `delta = sum over |alpha| >= 1 of S_alpha t^alpha / alpha!`, both from their
    /// partials, composed as truncated Taylor polynomials (no chain-rule formula).
    /// `inner[k - 1]` and `outer[k - 1]` hold the order-`k` partials.
    /// With `abs`, every partial is replaced by its absolute value: the same expression
    /// tree then evaluates `sum |term|`, the sum of the absolute values of the expanded
    /// chain-rule terms.
    fn compose(
        nvars: usize,
        order: usize,
        inner: &[Vec<Vec3>],
        outer: &[Vec<Vec3>],
        abs: bool,
    ) -> Vec<[f64; 3]> {
        let f = |x: f64| if abs { x.abs() } else { x };
        let ex = exponents(nvars);
        // delta per coordinate of the inner map
        let delta: Vec<Poly> = (0..3)
            .map(|c| {
                ex.iter()
                    .map(|&e| {
                        let k = e.iter().sum::<usize>();
                        let val = if k == 0 || k > order {
                            0.0
                        } else {
                            let i = multi(nvars, k).iter().position(|x| *x == e).unwrap();
                            let s = inner[k - 1][i];
                            f([s.x, s.y, s.z][c]) / e.iter().map(|&x| fact(x)).product::<f64>()
                        };
                        (e, val)
                    })
                    .collect()
            })
            .collect();
        let one: Poly = ex.iter().map(|&e| (e, if e == [0, 0, 0] { 1.0 } else { 0.0 })).collect();
        let mut g = vec![[0.0; 3]; ex.len()];
        for k in 1..=order {
            for (bi, beta) in multi(3, k).into_iter().enumerate() {
                let mut p = one.clone();
                for (c, &m) in beta.iter().enumerate() {
                    for _ in 0..m {
                        p = mul(&p, &delta[c], nvars);
                    }
                }
                let d = outer[k - 1][bi];
                let w = beta.iter().map(|&x| fact(x)).product::<f64>();
                for (gi, &e) in ex.iter().enumerate() {
                    let pc = coef(&p, e) / w;
                    g[gi][0] += f(d.x) * pc;
                    g[gi][1] += f(d.y) * pc;
                    g[gi][2] += f(d.z) * pc;
                }
            }
        }
        multi(nvars, order)
            .into_iter()
            .map(|e| {
                let gi = ex.iter().position(|x| *x == e).unwrap();
                let f = e.iter().map(|&x| fact(x)).product::<f64>();
                [g[gi][0] * f, g[gi][1] * f, g[gi][2] * f]
            })
            .collect()
    }

    /// `gamma(k) = k u / (1 - k u)` with `u = 2^-53`: the relative bound on `k`
    /// successive roundings (Higham, Accuracy and Stability of Numerical Algorithms,
    /// 2nd ed., Lemma 3.1).
    fn gamma(k: f64) -> f64 {
        let u = f64::EPSILON / 2.0;
        k * u / (1.0 - k * u)
    }

    /// Rounding depth bound `K` for both evaluations of one entry. The kernel's lifts
    /// add at most 56 terms per entry (`Duvw` of the volume form), each a product of
    /// at most 5 factors (4 multiplications), with no subtraction: depth <= 61.
    /// `compose` divides each inner partial by its factorials (1), multiplies three
    /// truncated polynomials (3 x (1 product + at most 20 added terms) = 63), scales by
    /// `1 / beta!` and the outer partial (2), adds over at most 19 `beta` (19), and
    /// multiplies by the output's factorials (1): depth <= 86. `K = 128` bounds both.
    const DEPTH: f64 = 128.0;

    /// Higham's bound needs no underflow or overflow. `assert_no_underflow` checks
    /// that every nonzero input lies in [1e-50, 1e50]. A product of at most 5 such
    /// factors and the constants (factorials, `1/beta!`, at most 6 in size) then stays
    /// within [1e-252, 1e252], normal in `f64`, and sums of at most 128 of them cannot
    /// overflow.
    fn assert_no_underflow(name: &str, vs: &[Vec3]) {
        for v in vs {
            for x in [v.x, v.y, v.z] {
                assert!(
                    x == 0.0 || (1e-50..=1e50).contains(&x.abs()),
                    "{name}: input {x} outside the range the rounding bound covers"
                );
            }
        }
    }

    /// Both values are expression trees of `+` and `x` (no subtraction) over the same
    /// inputs, whose exact values are the same multivariate polynomial: each is within
    /// `gamma(K) S` of it, where `S` is the tree evaluated on absolute values
    /// (Higham, Section 3.1; the expanded terms of both trees have the same positive
    /// coefficients, so `S` is the same for both). `abs` is that tree computed in
    /// floating point, `S <= abs / (1 - gamma(K))`. So `|got - want| <= 2 gamma(K) abs
    /// / (1 - gamma(K))` is the derived bound, not a chosen tolerance.
    fn assert_close(name: &str, got: &[Vec3], want: &[[f64; 3]], abs: &[[f64; 3]]) {
        assert_eq!(got.len(), want.len(), "{name}");
        let g = gamma(DEPTH);
        for ((gv, w), s) in got.iter().zip(want).zip(abs) {
            for ((a, b), s) in [gv.x, gv.y, gv.z].into_iter().zip(w).zip(s) {
                let tol = 2.0 * g * s / (1.0 - g);
                assert!((a - b).abs() <= tol, "{name}: {a} vs {b} (bound {tol})");
            }
        }
    }

    /// Replays every `Lift` and `Concat` case of the unit (all forms and orders; among
    /// them the 12 rows WR-45's retirement moves: `lift_f1_o3`, `lift_f2_o3`,
    /// `lift_f2_o3_axes`, `concat_n3` and 8 generated order-3 lifts and
    /// concatenations, which call the kernel-free lifts directly) against the
    /// composition of truncated Taylor polynomials built from the same partials. That
    /// composition is an independent statement of the multivariate chain rule; it
    /// agrees with the kernel's lifts within the derived rounding bound of
    /// `assert_close`. Upstream's third-order formulas (`Dxxz` for `Dxzz`,
    /// `Fuv`/`Fv` in `Duww`) differ from it on generic inputs.
    #[test]
    fn lifts_and_concatenations_are_the_taylor_composition() {
        let ctx = CaseContext {
            root: crate::case::repo_root(),
            seeds: MIN_GENERATED,
        };
        let (mut lifts, mut concats) = (0, 0);
        let mut checked: Vec<String> = Vec::new();
        for c in Runner.cases(&ctx).unwrap() {
            match c.parse::<Inputs>().unwrap() {
                Inputs::Lift { form, order, vecs } => {
                    let nvars = form.min(2) + 1;
                    let vs: Vec<Vec3> = vecs.iter().map(|&p| v3(p)).collect();
                    assert_no_underflow(&c.name, &vs);
                    let mut it = vs.into_iter();
                    let inner: Vec<Vec<Vec3>> = (1..=order)
                        .map(|k| it.by_ref().take(multi(nvars, k).len()).collect())
                        .collect();
                    let outer: Vec<Vec<Vec3>> = (1..=order)
                        .map(|k| it.by_ref().take(multi(3, k).len()).collect())
                        .collect();
                    assert!(it.next().is_none(), "{}", c.name);
                    let got = rust_lift(form, order, &vecs).unwrap();
                    assert_close(
                        &c.name,
                        &got,
                        &compose(nvars, order, &inner, &outer, false),
                        &compose(nvars, order, &inner, &outer, true),
                    );
                    lifts += 1;
                    checked.push(c.name.clone());
                }
                Inputs::Concat { n, a, b } => {
                    let first: Vec<Vec3> = a.iter().map(|&p| v3(p)).collect();
                    let second: Vec<Vec3> = b.iter().map(|&p| v3(p)).collect();
                    assert_no_underflow(&c.name, &first);
                    assert_no_underflow(&c.name, &second);
                    let got = concat_evals(n, &first, &second).unwrap();
                    let m = n + 1;
                    let at = |v: &[Vec3], e: [usize; 3]| v[(e[0] * m + e[1]) * m + e[2]];
                    let top = n.min(3);
                    for order in 1..=top {
                        let inner: Vec<Vec<Vec3>> = (1..=order)
                            .map(|k| multi(3, k).into_iter().map(|e| at(&first, e)).collect())
                            .collect();
                        let outer: Vec<Vec<Vec3>> = (1..=order)
                            .map(|k| multi(3, k).into_iter().map(|e| at(&second, e)).collect())
                            .collect();
                        let want = compose(3, order, &inner, &outer, false);
                        let abs = compose(3, order, &inner, &outer, true);
                        let gotk: Vec<Vec3> =
                            multi(3, order).into_iter().map(|e| at(&got, e)).collect();
                        assert_close(&format!("{} order {order}", c.name), &gotk, &want, &abs);
                    }
                    assert_eq!(at(&got, [0, 0, 0]), at(&second, [0, 0, 0]), "{}", c.name);
                    // every other stored slot (total order above min(n, 3)) is the
                    // kernel's undefined fill
                    assert_eq!(got.len(), m * m * m, "{}", c.name);
                    for i in 0..m {
                        for j in 0..m {
                            for l in 0..m {
                                if i + j + l > top {
                                    assert_eq!(
                                        at(&got, [i, j, l]),
                                        Vec3::UNDEF,
                                        "{} slot {i},{j},{l}",
                                        c.name
                                    );
                                }
                            }
                        }
                    }
                    concats += 1;
                    checked.push(c.name.clone());
                }
                _ => {}
            }
        }
        assert!(lifts > 0 && concats > 0, "{lifts} {concats}");
        for m in MOVED {
            assert!(checked.iter().any(|c| c == m), "moved row {m} not replayed");
        }
    }
}
