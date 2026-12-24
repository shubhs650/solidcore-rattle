// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.crv_nurb`: NLib curve evaluation and geometry (points,
//! derivatives, tangents, curvature, Frenet frames, boxes, affine and projective maps,
//! reversal, reparametrisation, Greville abscissae, linear / degenerate segments,
//! line and circle recognition, closure continuity).
//!
//! Ported from upstream
//! `source/SMLib/src/NL_CrvNurb.cpp`; checked against its golden. Rust: `solidcore::nurbs::crv_nurb` (methods on
//! `solidcore::nurbs::crv_basic::Curve`).
//!
//! Each case runs one routine (`inputs.op`) on one curve (none for `line`). Both
//! sides produce the same flat record of doubles, split into keys by [`to_output`]:
//! `status` (`0` ok, else the `NL_*_ERR` number; `-1` on the Rust side for a non-NLib
//! error, which never matches), then on success the outputs. A curve output is
//! `dims = [n, p, m]`, the control points in use (`cpts`, x y z w) and the knots in
//! use (`u`). The C++ side may run `project` / `reverse` in place (`inplace`); the
//! Rust side runs [`Curve::reverse`] for in-place and [`Curve::reversed`] otherwise.
//!
//! A curve input is inline (`cpts` `[x, y, z, w]`, degree `p`, knots `u`) or an
//! upstream `.smc` file (`{"smc": {"$upstream_file": "curve0.smc"}}`, read here as
//! `N_CrvReadFromFilePtr` does). `degen_segs` is deferred on the Rust side whenever it
//! needs `N_CrvArcLength` (unit `nlib.crv_geom`). Every run has at least
//! [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_nurb::{greville_abscissa, line_from_pt_and_vector, CurveType, Projection};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, MatrixType, RealMatrix, NOW, NOZ};
use solidcore::{SolidError, Vec3};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::{flag, v3};
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `nlib.crv_nurb` runner.
pub struct Runner;

/// An inline curve.
#[derive(Debug, Clone)]
struct InlineCrv {
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for InlineCrv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineCrv", 3)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineCrv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["cpts", "p", "u"];
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct InlineCrv", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(InlineCrv {
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["cpts", "p", "u"]))
    }
}

/// A curve input.
#[derive(Debug, Clone)]
enum CrvIn {
    /// An upstream `.smc` file (absolute path after fixture expansion).
    File { smc: String },
    /// Inline data.
    Inline(InlineCrv),
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CrvIn::File { smc } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("smc", smc)?;
                __state.end()
            }
            CrvIn::Inline(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["smc"];
            let mut smc = None;
            for __entry in ::serde::de::fields(__content, "struct variant CrvIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "smc" => ::serde::de::set(&mut smc, "smc", __value)?,
                    _ => {}
                }
            }
            Ok(CrvIn::File {
                smc: ::serde::de::required(smc, "smc")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __inline(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            Ok(CrvIn::Inline(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __inline(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("CrvIn"))
    }
}

/// A parameter: a value, or `{"knot": i}` for the curve's knot `U[i]` (lets
/// fixtures name knots of `.smc` files exactly; JSON text need not round-trip).
#[derive(Debug, Clone, Copy)]
enum Param {
    /// The parameter value.
    Value(f64),
    /// Knot `U[knot]` of the case's curve.
    Knot { knot: usize },
}

impl ::serde::Serialize for Param {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Param::Value(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Param::Knot { knot } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Param", 1)?;
                __state.serialize_field("knot", knot)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Param {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __value(__content: ::serde::de::Content) -> ::std::result::Result<Param, ::serde::de::ContentError> {
            Ok(Param::Value(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __value(__content.clone()) {
            return Ok(__value);
        }
        fn __knot(__content: ::serde::de::Content) -> ::std::result::Result<Param, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["knot"];
            let mut knot = None;
            for __entry in ::serde::de::fields(__content, "struct variant Param::Knot", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "knot" => ::serde::de::set(&mut knot, "knot", __value)?,
                    _ => {}
                }
            }
            Ok(Param::Knot {
                knot: ::serde::de::required(knot, "knot")?,
            })
        }
        if let Ok(__value) = __knot(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("Param"))
    }
}

impl Param {
    fn get(self, c: &InlineCrv) -> Result<f64, HarnessError> {
        match self {
            Param::Value(v) => Ok(v),
            Param::Knot { knot } => c
                .u
                .get(knot)
                .copied()
                .ok_or_else(|| harness(format!("no knot {knot}"))),
        }
    }
}


/// Evaluation side (`NL_LEFT` / `NL_RIGHT`).
#[derive(Debug, Clone, Copy, Default)]
enum SideIn {
    #[default]
    Left,
    Right,
}

impl ::serde::Serialize for SideIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SideIn::Left => __serializer.serialize_unit_variant("SideIn", 0, "left"),
            SideIn::Right => __serializer.serialize_unit_variant("SideIn", 1, "right"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SideIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["left", "right"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "left" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SideIn::Left)
            }
            "right" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SideIn::Right)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl SideIn {

    fn side(self) -> Side {
        match self {
            SideIn::Left => Side::Left,
            SideIn::Right => Side::Right,
        }
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Greville {
        crv: CrvIn,
        deg: usize,
        idx: usize,
    },
    Curvature {
        crv: CrvIn,
        u: Param,
        side: SideIn,
        circle: bool,
    },
    Eval {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    Bbox {
        crv: CrvIn,
    },
    Derivs {
        crv: CrvIn,
        u: Param,
        side: SideIn,
        der: usize,
    },
    Tangent {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    Frenet {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    Transform {
        crv: CrvIn,
        m: [f64; 16],
    },
    MinMax {
        crv: CrvIn,
    },
    Line {
        p: [f64; 3],
        v: [f64; 3],
    },
    Scale {
        crv: CrvIn,
        c: [f64; 3],
        f: [f64; 3],
    },
    ScaleCpts {
        crv: CrvIn,
        f: f64,
    },
    Translate {
        crv: CrvIn,
        t: [f64; 3],
    },
    Project {
        crv: CrvIn,
        o: [f64; 3],
        n: [f64; 3],
        e: [f64; 3],
        perspective: bool,
        inplace: bool,
    },
    Reverse {
        crv: CrvIn,
        inplace: bool,
    },
    BboxDiag {
        crv: CrvIn,
    },
    MaxPos {
        crv: CrvIn,
    },
    LinearSegs {
        crv: CrvIn,
        tol: f64,
    },
    DegenSegs {
        crv: CrvIn,
        tol: f64,
    },
    Reparam {
        crv: CrvIn,
        ul: f64,
        ur: f64,
    },
    GetType {
        crv: CrvIn,
        tol: f64,
    },
    CurvDeriv {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    Closed {
        crv: CrvIn,
        n: usize,
        tols: [f64; 3],
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Greville { crv, deg, idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"greville")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("deg", deg)?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            Inputs::Curvature { crv, u, side, circle } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"curvature")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("circle", circle)?;
                __state.end()
            }
            Inputs::Eval { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::Bbox { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"bbox")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::Derivs { crv, u, side, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"derivs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
            Inputs::Tangent { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"tangent")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::Frenet { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"frenet")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::Transform { crv, m } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("m", m)?;
                __state.end()
            }
            Inputs::MinMax { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"min_max")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::Line { p, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"line")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Inputs::Scale { crv, c, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"scale")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("f", f)?;
                __state.end()
            }
            Inputs::ScaleCpts { crv, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"scale_cpts")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("f", f)?;
                __state.end()
            }
            Inputs::Translate { crv, t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"translate")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            Inputs::Project { crv, o, n, e, perspective, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"project")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("perspective", perspective)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::Reverse { crv, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"reverse")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::BboxDiag { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"bbox_diag")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::MaxPos { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"max_pos")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::LinearSegs { crv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"linear_segs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::DegenSegs { crv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"degen_segs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Reparam { crv, ul, ur } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"reparam")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("ul", ul)?;
                __state.serialize_field("ur", ur)?;
                __state.end()
            }
            Inputs::GetType { crv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"get_type")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::CurvDeriv { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"curv_deriv")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::Closed { crv, n, tols } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"closed")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("tols", tols)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["greville", "curvature", "eval", "bbox", "derivs", "tangent", "frenet", "transform", "min_max", "line", "scale", "scale_cpts", "translate", "project", "reverse", "bbox_diag", "max_pos", "linear_segs", "degen_segs", "reparam", "get_type", "curv_deriv", "closed"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "greville" => {
                const __FIELDS: &[&str] = &["crv", "deg", "idx"];
                let mut crv = None;
                let mut deg = None;
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Greville", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Greville {
                    crv: ::serde::de::required(crv, "crv")?,
                    deg: ::serde::de::required(deg, "deg")?,
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "curvature" => {
                const __FIELDS: &[&str] = &["crv", "u", "side", "circle"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                let mut circle = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Curvature", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "circle" => ::serde::de::set(&mut circle, "circle", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Curvature {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    circle: circle.unwrap_or_default(),
                })
            }
            "eval" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Eval {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "bbox" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Bbox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Bbox {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "derivs" => {
                const __FIELDS: &[&str] = &["crv", "u", "side", "der"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Derivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Derivs {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    der: ::serde::de::required(der, "der")?,
                })
            }
            "tangent" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Tangent", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Tangent {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "frenet" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Frenet", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Frenet {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "transform" => {
                const __FIELDS: &[&str] = &["crv", "m"];
                let mut crv = None;
                let mut m = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Transform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "m" => ::serde::de::set(&mut m, "m", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Transform {
                    crv: ::serde::de::required(crv, "crv")?,
                    m: ::serde::de::required(m, "m")?,
                })
            }
            "min_max" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MinMax", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MinMax {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "line" => {
                const __FIELDS: &[&str] = &["p", "v"];
                let mut p = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Line {
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "scale" => {
                const __FIELDS: &[&str] = &["crv", "c", "f"];
                let mut crv = None;
                let mut c = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Scale", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Scale {
                    crv: ::serde::de::required(crv, "crv")?,
                    c: ::serde::de::required(c, "c")?,
                    f: ::serde::de::required(f, "f")?,
                })
            }
            "scale_cpts" => {
                const __FIELDS: &[&str] = &["crv", "f"];
                let mut crv = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ScaleCpts", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ScaleCpts {
                    crv: ::serde::de::required(crv, "crv")?,
                    f: ::serde::de::required(f, "f")?,
                })
            }
            "translate" => {
                const __FIELDS: &[&str] = &["crv", "t"];
                let mut crv = None;
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Translate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Translate {
                    crv: ::serde::de::required(crv, "crv")?,
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "project" => {
                const __FIELDS: &[&str] = &["crv", "o", "n", "e", "perspective", "inplace"];
                let mut crv = None;
                let mut o = None;
                let mut n = None;
                let mut e = None;
                let mut perspective = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Project", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "perspective" => ::serde::de::set(&mut perspective, "perspective", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Project {
                    crv: ::serde::de::required(crv, "crv")?,
                    o: ::serde::de::required(o, "o")?,
                    n: ::serde::de::required(n, "n")?,
                    e: ::serde::de::required(e, "e")?,
                    perspective: perspective.unwrap_or_default(),
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "reverse" => {
                const __FIELDS: &[&str] = &["crv", "inplace"];
                let mut crv = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Reverse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Reverse {
                    crv: ::serde::de::required(crv, "crv")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "bbox_diag" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BboxDiag", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BboxDiag {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "max_pos" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MaxPos", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MaxPos {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "linear_segs" => {
                const __FIELDS: &[&str] = &["crv", "tol"];
                let mut crv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::LinearSegs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::LinearSegs {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "degen_segs" => {
                const __FIELDS: &[&str] = &["crv", "tol"];
                let mut crv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::DegenSegs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::DegenSegs {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "reparam" => {
                const __FIELDS: &[&str] = &["crv", "ul", "ur"];
                let mut crv = None;
                let mut ul = None;
                let mut ur = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Reparam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "ul" => ::serde::de::set(&mut ul, "ul", __value)?,
                        "ur" => ::serde::de::set(&mut ur, "ur", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Reparam {
                    crv: ::serde::de::required(crv, "crv")?,
                    ul: ::serde::de::required(ul, "ul")?,
                    ur: ::serde::de::required(ur, "ur")?,
                })
            }
            "get_type" => {
                const __FIELDS: &[&str] = &["crv", "tol"];
                let mut crv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::GetType", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::GetType {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "curv_deriv" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CurvDeriv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CurvDeriv {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "closed" => {
                const __FIELDS: &[&str] = &["crv", "n", "tols"];
                let mut crv = None;
                let mut n = None;
                let mut tols = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Closed", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "tols" => ::serde::de::set(&mut tols, "tols", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Closed {
                    crv: ::serde::de::required(crv, "crv")?,
                    n: ::serde::de::required(n, "n")?,
                    tols: ::serde::de::required(tols, "tols")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Inputs {
    fn crv(&self) -> Option<&CrvIn> {
        match self {
            Inputs::Line { .. } => None,
            Inputs::Greville { crv, .. }
            | Inputs::Curvature { crv, .. }
            | Inputs::Eval { crv, .. }
            | Inputs::Bbox { crv }
            | Inputs::Derivs { crv, .. }
            | Inputs::Tangent { crv, .. }
            | Inputs::Frenet { crv, .. }
            | Inputs::Transform { crv, .. }
            | Inputs::MinMax { crv }
            | Inputs::Scale { crv, .. }
            | Inputs::ScaleCpts { crv, .. }
            | Inputs::Translate { crv, .. }
            | Inputs::Project { crv, .. }
            | Inputs::Reverse { crv, .. }
            | Inputs::BboxDiag { crv }
            | Inputs::MaxPos { crv }
            | Inputs::LinearSegs { crv, .. }
            | Inputs::DegenSegs { crv, .. }
            | Inputs::Reparam { crv, .. }
            | Inputs::GetType { crv, .. }
            | Inputs::CurvDeriv { crv, .. }
            | Inputs::Closed { crv, .. } => Some(crv),
        }
    }

    /// The case's parameter `u`, if any.
    fn param(&self) -> Option<Param> {
        match self {
            Inputs::Curvature { u, .. }
            | Inputs::Eval { u, .. }
            | Inputs::Derivs { u, .. }
            | Inputs::Tangent { u, .. }
            | Inputs::Frenet { u, .. }
            | Inputs::CurvDeriv { u, .. } => Some(*u),
            _ => None,
        }
    }

    /// The case's side, if any.
    fn side(&self) -> SideIn {
        match self {
            Inputs::Curvature { side, .. }
            | Inputs::Eval { side, .. }
            | Inputs::Derivs { side, .. }
            | Inputs::Tangent { side, .. }
            | Inputs::Frenet { side, .. }
            | Inputs::CurvDeriv { side, .. } => *side,
            _ => SideIn::Left,
        }
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let c = crate::fixtures::text_curve::read(path)?;
    Ok(InlineCrv {
        cpts: c.cpts,
        p: c.p,
        u: c.u,
    })
}

fn resolve(c: &CrvIn) -> Result<InlineCrv, HarnessError> {
    match c {
        CrvIn::File { smc } => read_smc(smc),
        CrvIn::Inline(c) => Ok(c.clone()),
    }
}

fn to_curve(c: &InlineCrv) -> Result<Curve, HarnessError> {
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve: {e}")))
}


fn resolve_opt(c: Option<&CrvIn>) -> Result<Option<InlineCrv>, HarnessError> {
    c.map(resolve).transpose()
}

// ---- records ----------------------------------------------------------------------

fn take<'a>(flat: &'a [f64], at: &mut usize, k: usize) -> Result<&'a [f64], HarnessError> {
    let part = at
        .checked_add(k)
        .and_then(|end| flat.get(*at..end))
        .ok_or_else(|| harness(format!("record too short ({} values)", flat.len())))?;
    *at += k;
    Ok(part)
}

fn count(x: f64) -> Result<usize, HarnessError> {
    if x.fract() != 0.0 || !(0.0..=1e7).contains(&x) {
        return Err(harness(format!("bad count {x} in record")));
    }
    Ok(x as usize)
}

/// Splits a curve dump starting at `at` into `<pfx>dims`, `<pfx>cpts`, `<pfx>u`.
fn split_dump(flat: &[f64], at: &mut usize, pfx: &str, mut out: Output) -> Result<Output, HarnessError> {
    let dims = take(flat, at, 3)?;
    let n = count(dims.first().copied().unwrap_or(f64::NAN))?;
    let m = count(dims.get(2).copied().unwrap_or(f64::NAN))?;
    out = out.values(&format!("{pfx}dims"), dims.to_vec());
    let c = take(flat, at, 4 * (n + 1))?;
    out = out.values(&format!("{pfx}cpts"), c.to_vec());
    let u = take(flat, at, m + 1)?;
    Ok(out.values(&format!("{pfx}u"), u.to_vec()))
}


/// Splits `k` values at `at` into `key`.
fn vals(flat: &[f64], at: &mut usize, key: &str, k: usize, out: Output) -> Result<Output, HarnessError> {
    Ok(out.values(key, take(flat, at, k)?.to_vec()))
}

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let status = take(flat, &mut at, 1)?.to_vec();
    let ok = status == [0.0];
    let mut out = Output::new().values("status", status);
    if ok {
        let a = &mut at;
        out = match i {
            Inputs::Greville { .. } => vals(flat, a, "g", 1, out)?,
            Inputs::Curvature { circle, .. } => {
                out = vals(flat, a, "kappa", 1, out)?;
                out = vals(flat, a, "p", 3, out)?;
                out = vals(flat, a, "t", 3, out)?;
                if *circle {
                    out = vals(flat, a, "c", 3, out)?;
                    out = vals(flat, a, "n", 3, out)?;
                }
                out
            }
            Inputs::Eval { .. } => vals(flat, a, "p", 3, out)?,
            Inputs::Bbox { .. } => vals(flat, a, "box", 6, out)?,
            Inputs::Derivs { der, .. } => vals(flat, a, "d", 3 * (der + 1), out)?,
            Inputs::Tangent { .. } => {
                out = vals(flat, a, "p", 3, out)?;
                vals(flat, a, "t", 3, out)?
            }
            Inputs::Frenet { .. } => {
                out = vals(flat, a, "p", 3, out)?;
                out = vals(flat, a, "t", 3, out)?;
                out = vals(flat, a, "n", 3, out)?;
                vals(flat, a, "b", 3, out)?
            }
            Inputs::MinMax { .. } => vals(flat, a, "w", 4, out)?,
            Inputs::Transform { .. }
            | Inputs::Line { .. }
            | Inputs::Scale { .. }
            | Inputs::ScaleCpts { .. }
            | Inputs::Translate { .. }
            | Inputs::Project { .. }
            | Inputs::Reverse { .. }
            | Inputs::Reparam { .. } => split_dump(flat, a, "", out)?,
            Inputs::BboxDiag { .. } => vals(flat, a, "d", 1, out)?,
            Inputs::MaxPos { .. } => {
                out = vals(flat, a, "p", 3, out)?;
                vals(flat, a, "mag", 1, out)?
            }
            Inputs::LinearSegs { .. } | Inputs::DegenSegs { .. } => {
                let k = take(flat, a, 1)?.to_vec();
                let n = count(k.first().copied().unwrap_or(f64::NAN))?;
                out = out.values("count", k);
                let w = if matches!(i, Inputs::LinearSegs { .. }) { 3 } else { 2 };
                vals(flat, a, "segs", w * n, out)?
            }
            Inputs::GetType { .. } => {
                let t = take(flat, a, 1)?.to_vec();
                let typ = t.first().copied().unwrap_or(f64::NAN);
                out = out.values("type", t);
                if typ == 1.0 {
                    vals(flat, a, "geom", 6, out)?
                } else if typ == 2.0 {
                    vals(flat, a, "geom", 14, out)?
                } else {
                    out
                }
            }
            Inputs::CurvDeriv { .. } => vals(flat, a, "kpp", 1, out)?,
            Inputs::Closed { .. } => vals(flat, a, "closed", 1, out)?,
        };
    }
    if at != flat.len() {
        return Err(harness(format!(
            "record has {} values, layout used {at}",
            flat.len()
        )));
    }
    Ok(out)
}

// ---- Rust side --------------------------------------------------------------------

fn dump(o: &mut Vec<f64>, c: &Curve) {
    o.extend([c.n() as f64, c.degree() as f64, c.m() as f64]);
    for pw in c.cpts() {
        o.extend(pw.to_array());
    }
    o.extend_from_slice(c.knots());
}

/// Status of a Rust error: the NLib number, `-1` for anything else.
fn status(e: &SolidError) -> f64 {
    match e {
        e if nlib_number(e).is_some() => f64::from(nlib_number(e).unwrap_or_default()),
        _ => -1.0,
    }
}


fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn rust_body(i: &Inputs, cur: Option<Curve>, u: f64, o: &mut Vec<f64>) -> Result<(), SolidError> {
    let side = i.side().side();
    let need = || SolidError::InvalidInput {
        operation: "difftest::nlib_crv_nurb",
        reason: "case needs a curve",
    };
    if let Inputs::Line { p, v } = i {
        dump(o, &line_from_pt_and_vector(v3(*p), v3(*v))?);
        return Ok(());
    }
    let mut cur = cur.ok_or_else(need)?;
    match i {
        Inputs::Line { .. } => {}
        Inputs::Greville { deg, idx, .. } => o.push(greville_abscissa(cur.knots(), *deg, *idx)?),
        Inputs::Curvature { circle, .. } => {
            let c = cur.eval_curvature(u, side, *circle)?;
            o.push(c.kappa);
            push3(o, c.point);
            push3(o, c.tangent);
            if let Some((cc, nn)) = c.circle {
                push3(o, cc);
                push3(o, nn);
            }
        }
        Inputs::Eval { .. } => push3(o, cur.eval(u, side)?),
        Inputs::Bbox { .. } => {
            let b = cur.bbox()?;
            o.extend([b.xl, b.xr, b.yb, b.yt, b.zn, b.zf]);
        }
        Inputs::Derivs { der, .. } => {
            for d in cur.derivs(u, side, *der)? {
                push3(o, d);
            }
        }
        Inputs::Tangent { .. } => {
            let (p, t) = cur.eval_tangent(u, side)?;
            push3(o, p);
            push3(o, t);
        }
        Inputs::Frenet { .. } => {
            let f = cur.eval_frenet_frame(u, side)?;
            push3(o, f.point);
            push3(o, f.tangent);
            push3(o, f.normal);
            push3(o, f.binormal);
        }
        Inputs::Transform { m, .. } => {
            let rows = m.chunks(4).map(<[f64]>::to_vec).collect();
            let rma = RealMatrix::from_rows(3, 3, rows, MatrixType::Full, 3)?;
            cur.transform(&rma)?;
            dump(o, &cur);
        }
        Inputs::MinMax { .. } => {
            let w = cur.min_max_weights_and_pts();
            o.extend([w.wmin, w.wmax, w.pmin, w.pmax]);
        }
        Inputs::Scale { c, f, .. } => {
            cur.scale(v3(*c), v3(*f));
            dump(o, &cur);
        }
        Inputs::ScaleCpts { f, .. } => {
            cur.scale_cpts(*f);
            dump(o, &cur);
        }
        Inputs::Translate { t, .. } => {
            cur.translate(v3(*t));
            dump(o, &cur);
        }
        Inputs::Project {
            o: po,
            n,
            e,
            perspective,
            ..
        } => {
            let prj = if *perspective {
                Projection::Perspective
            } else {
                Projection::Parallel
            };
            dump(o, &cur.project_onto_plane(v3(*po), v3(*n), v3(*e), prj)?);
        }
        Inputs::Reverse { inplace, .. } => {
            if *inplace {
                cur.reverse()?;
                dump(o, &cur);
            } else {
                dump(o, &cur.reversed()?);
            }
        }
        Inputs::BboxDiag { .. } => o.push(cur.bbox_max_diag_dist()?),
        Inputs::MaxPos { .. } => {
            let (p, mag) = cur.max_pos_vector();
            push3(o, p);
            o.push(mag);
        }
        Inputs::LinearSegs { tol, .. } => {
            let segs = cur.linear_segs(*tol)?;
            o.push(segs.len() as f64);
            for s in segs {
                o.extend([s.start, s.end, flag(s.linear)]);
            }
        }
        Inputs::DegenSegs { tol, .. } => {
            let segs = cur.degen_segs(*tol)?;
            o.push(segs.len() as f64);
            for (a, b) in segs {
                o.extend([a, b]);
            }
        }
        Inputs::Reparam { ul, ur, .. } => {
            cur.reparam(*ul, *ur)?;
            dump(o, &cur);
        }
        Inputs::GetType { tol, .. } => {
            let t = cur.get_type(*tol)?;
            o.push(f64::from(t.flag()));
            match t {
                CurveType::Line { start, dir } => {
                    push3(o, start);
                    push3(o, dir);
                }
                CurveType::Circle {
                    center,
                    normal,
                    x_axis,
                    y_axis,
                    radius,
                    angle,
                } => {
                    push3(o, center);
                    push3(o, normal);
                    push3(o, x_axis);
                    push3(o, y_axis);
                    o.extend([radius, angle]);
                }
                CurveType::FreeForm => {}
            }
        }
        Inputs::CurvDeriv { .. } => o.push(cur.curvature_deriv(u, side)?),
        Inputs::Closed { n, tols, .. } => o.push(flag(cur.is_closed_continuity(*n, tols)?)),
    }
    Ok(())
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let c = resolve_opt(i.crv())?;
    let cur = c.as_ref().map(to_curve).transpose()?;
    // Parameters first, so a bad knot index is a harness error on both sides.
    let u = match (i.param(), &c) {
        (Some(p), Some(c)) => p.get(c)?,
        _ => 0.0,
    };
    let mut o = vec![0.0];
    match rust_body(i, cur, u, &mut o) {
        Ok(()) => to_output(i, &o),
        Err(e) => match Output::unported(&e) {
            Some(d) => Ok(d),
            None => to_output(i, &[status(&e)]),
        },
    }
}

// ---- generated cases --------------------------------------------------------------

/// A random clamped curve: degree 1..=5 (rarely up to 8), `n - p` interior knots
/// with multiplicities up to `p`, 2D or 3D, rational or not.
fn gen_crv(rng: &mut Rng) -> InlineCrv {
    let p = if rng.chance(0.1) {
        6 + rng.below(3) as usize
    } else {
        1 + rng.below(5) as usize
    };
    let n = p + rng.below(9) as usize;
    let (a, len) = if rng.chance(0.3) {
        (rng.below(5) as f64 - 2.0, 1.0 + rng.below(6) as f64)
    } else {
        (rng.uniform(-5.0, 5.0), rng.uniform(0.25, 10.0))
    };
    let b = a + len;
    let integral = rng.chance(0.3);
    // Distinct values strictly inside (a, b), each with multiplicity 1..=p.
    let mut inner: Vec<f64> = Vec::new();
    let mut used: Vec<f64> = Vec::new();
    let mut remaining = n - p;
    while remaining > 0 {
        let mut v = a + 0.5 * len;
        for attempt in 0..32 {
            v = if integral && attempt < 16 {
                a + len * (1.0 + rng.below(15) as f64) / 16.0
            } else {
                rng.uniform(a, b)
            };
            if v > a && v < b && !used.contains(&v) {
                break;
            }
        }
        if v <= a || v >= b || used.contains(&v) {
            break;
        }
        used.push(v);
        let mult = if rng.chance(0.25) {
            1 + rng.below(p.min(remaining) as u64) as usize
        } else {
            1
        };
        inner.extend(std::iter::repeat_n(v, mult));
        remaining -= mult;
    }
    inner.sort_by(f64::total_cmp);
    // Fewer interior knots than asked for (no distinct value found): fewer points.
    let n = p + inner.len();
    let mut u = vec![a; p + 1];
    u.extend(inner);
    u.extend(std::iter::repeat_n(b, p + 1));

    let three_d = rng.chance(0.8);
    let rational = rng.chance(0.3);
    let cpts = (0..=n)
        .map(|_| {
            let [x, y, z] = rng.point3(-10.0, 10.0);
            let w = if rational { rng.uniform(0.3, 3.0) } else { 1.0 };
            let z = if three_d { z * w } else { NOZ };
            [x * w, y * w, z, if rational { w } else { NOW }]
        })
        .collect();
    InlineCrv { cpts, p, u }
}

/// Distinct interior knots of `u` (degree `p`).
fn interior(c: &InlineCrv) -> Vec<f64> {
    let p = c.p;
    let mut v: Vec<f64> = c
        .u
        .get(p + 1..c.u.len() - p - 1)
        .unwrap_or(&[])
        .to_vec();
    v.dedup();
    v
}

/// A random rotation (orthonormal columns) from three uniform angles.
fn gen_frame(rng: &mut Rng) -> [[f64; 3]; 3] {
    let (a, b, c) = (
        rng.uniform(0.0, std::f64::consts::TAU),
        rng.uniform(0.0, std::f64::consts::TAU),
        rng.uniform(0.0, std::f64::consts::TAU),
    );
    let (sa, ca) = det::sin_cos(a);
    let (sb, cb) = det::sin_cos(b);
    let (sc, cc) = det::sin_cos(c);
    [
        [ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc],
        [sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc],
        [-sb, cb * sc, cb * cc],
    ]
}

fn apply(f: &[[f64; 3]; 3], o: [f64; 3], x: f64, y: f64) -> [f64; 3] {
    [
        o[0] + f[0][0] * x + f[0][1] * y,
        o[1] + f[1][0] * x + f[1][1] * y,
        o[2] + f[2][0] * x + f[2][1] * y,
    ]
}

/// A rational quadratic circular arc (or full circle) in a random plane: the
/// standard construction with arcs of at most 90 degrees.
fn gen_circle(rng: &mut Rng) -> InlineCrv {
    let full = rng.chance(0.3);
    let sweep = if full {
        2.0 * std::f64::consts::PI
    } else {
        rng.uniform(0.2, 2.0 * std::f64::consts::PI - 0.2)
    };
    let narcs = if full { 4 } else { 1 + (sweep / (0.5 * std::f64::consts::PI)) as usize };
    let narcs = narcs.min(4);
    let r = rng.uniform(0.1, 20.0);
    let o = rng.point3(-10.0, 10.0);
    let planar = rng.chance(0.3);
    let f = if planar {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    } else {
        gen_frame(rng)
    };
    let three_d = !planar || rng.chance(0.5);
    let dth = sweep / narcs as f64;
    let w1 = det::cos(0.5 * dth);
    let start = rng.uniform(0.0, 6.0);
    let mut cpts = Vec::new();
    let mut push = |pt: [f64; 3], w: f64| {
        let z = if three_d { pt[2] * w } else { NOZ };
        cpts.push([pt[0] * w, pt[1] * w, z, w]);
    };
    let at = |t: f64, s: f64| apply(&f, o, s * det::cos(t), s * det::sin(t));
    push(at(start, r), 1.0);
    for k in 0..narcs {
        let t0 = start + k as f64 * dth;
        let t1 = t0 + dth;
        push(at(0.5 * (t0 + t1), r / w1), w1);
        push(at(t1, r), 1.0);
    }
    let mut u = vec![0.0; 3];
    for k in 1..narcs {
        let v = k as f64 / narcs as f64;
        u.extend([v, v]);
    }
    u.extend([1.0; 3]);
    InlineCrv { cpts, p: 2, u }
}

/// A curve whose control points lie on a line (monotone or with a fold), optionally
/// with a small perpendicular perturbation.
fn gen_line(rng: &mut Rng) -> InlineCrv {
    let mut c = gen_crv(rng);
    let a = rng.point3(-10.0, 10.0);
    let d = rng.point3(-5.0, 5.0);
    let n = c.cpts.len();
    let fold = rng.chance(0.15);
    let eps = *rng.choose(&[0.0, 0.0, 1e-9, 1e-6, 1e-3]).unwrap_or(&0.0);
    let mut ts: Vec<f64> = (0..n).map(|_| rng.unit()).collect();
    if !fold {
        ts.sort_by(f64::total_cmp);
        if let Some(t) = ts.first_mut() {
            *t = 0.0;
        }
        if let Some(t) = ts.last_mut() {
            *t = 1.0;
        }
    }
    for (cp, t) in c.cpts.iter_mut().zip(ts) {
        let w = if cp[3] == NOW { 1.0 } else { cp[3] };
        let p = [
            a[0] + t * d[0] + eps * rng.uniform(-1.0, 1.0),
            a[1] + t * d[1] + eps * rng.uniform(-1.0, 1.0),
            a[2] + t * d[2] + eps * rng.uniform(-1.0, 1.0),
        ];
        cp[0] = p[0] * w;
        cp[1] = p[1] * w;
        if cp[2] != NOZ {
            cp[2] = p[2] * w;
        }
    }
    c
}

/// A curve with runs of coincident control points (degenerate spans), or entirely
/// collapsed to a point.
fn gen_degen(rng: &mut Rng) -> InlineCrv {
    let mut c = gen_crv(rng);
    let n = c.cpts.len();
    if rng.chance(0.2) {
        let first = c.cpts.first().copied().unwrap_or([0.0; 4]);
        for cp in &mut c.cpts {
            let w = if cp[3] == NOW { 1.0 } else { cp[3] };
            let f = if first[3] == NOW { 1.0 } else { first[3] };
            cp[0] = first[0] / f * w;
            cp[1] = first[1] / f * w;
            if cp[2] != NOZ {
                cp[2] = first[2] / f * w;
            }
        }
        return c;
    }
    let start = rng.below(n as u64) as usize;
    let len = 1 + rng.below((c.p + 2) as u64) as usize;
    let base = c.cpts.get(start).copied().unwrap_or([0.0; 4]);
    for k in start..(start + len).min(n) {
        if let Some(cp) = c.cpts.get_mut(k) {
            let w = if cp[3] == NOW { 1.0 } else { cp[3] };
            let bw = if base[3] == NOW { 1.0 } else { base[3] };
            cp[0] = base[0] / bw * w;
            cp[1] = base[1] / bw * w;
            if cp[2] != NOZ {
                cp[2] = base[2] / bw * w;
            }
        }
    }
    c
}

/// A closed curve: the last control point equals the first.
fn gen_closed(rng: &mut Rng) -> InlineCrv {
    let mut c = gen_crv(rng);
    if let (Some(&first), Some(last)) = (c.cpts.first(), c.cpts.last().copied()) {
        let w = if last[3] == NOW { 1.0 } else { last[3] };
        let f = if first[3] == NOW { 1.0 } else { first[3] };
        let n = c.cpts.len();
        if let Some(cp) = c.cpts.get_mut(n - 1) {
            cp[0] = first[0] / f * w;
            cp[1] = first[1] / f * w;
            if cp[2] != NOZ {
                cp[2] = first[2] / f * w;
            }
        }
    }
    c
}

fn gen_any_crv(rng: &mut Rng) -> InlineCrv {
    match rng.below(10) {
        0 | 1 => gen_circle(rng),
        2 => gen_line(rng),
        3 => gen_degen(rng),
        4 => gen_closed(rng),
        _ => gen_crv(rng),
    }
}

/// A parameter for `c`: random interior, an interior knot, an end, or just outside.
fn gen_u(rng: &mut Rng, c: &InlineCrv) -> f64 {
    let a = c.u.first().copied().unwrap_or(0.0);
    let b = c.u.last().copied().unwrap_or(1.0);
    let knots = interior(c);
    let roll = rng.unit();
    if roll < 0.1 {
        if rng.chance(0.5) {
            a
        } else {
            b
        }
    } else if roll < 0.3 && !knots.is_empty() {
        knots.get(rng.below(knots.len() as u64) as usize).copied().unwrap_or(a)
    } else if roll < 0.33 {
        if rng.chance(0.5) {
            a - (b - a) * 1e-3
        } else {
            b + (b - a) * 1e-3
        }
    } else {
        rng.uniform(a, b)
    }
}

fn gen_side(rng: &mut Rng) -> SideIn {
    if rng.chance(0.5) {
        SideIn::Left
    } else {
        SideIn::Right
    }
}

fn gen_tol(rng: &mut Rng) -> f64 {
    *rng
        .choose(&[1e-12, 1e-9, 1e-6, 1e-4, 1e-3, 1e-2, 0.1, 1.0, 10.0])
        .unwrap_or(&1e-6)
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let c = gen_any_crv(rng);
    let u = Param::Value(gen_u(rng, &c));
    let side = gen_side(rng);
    let crv = |c: InlineCrv| CrvIn::Inline(c);
    match rng.below(23) {
        0 => {
            let m = c.u.len() - 1;
            let deg = if rng.chance(0.05) { 0 } else { 1 + rng.below(c.p as u64 + 1) as usize };
            let idx = rng.below((m + 2) as u64) as usize;
            Inputs::Greville { crv: crv(c), deg, idx }
        }
        1 => Inputs::Curvature {
            crv: crv(c),
            u,
            side,
            circle: rng.chance(0.6),
        },
        2 => Inputs::Eval { crv: crv(c), u, side },
        3 => Inputs::Bbox { crv: crv(c) },
        4 => {
            let der = rng.below(6) as usize;
            Inputs::Derivs { crv: crv(c), u, side, der }
        }
        5 => Inputs::Tangent { crv: crv(c), u, side },
        6 => Inputs::Frenet { crv: crv(c), u, side },
        7 => {
            let f = gen_frame(rng);
            let t = rng.point3(-10.0, 10.0);
            let s = rng.uniform(0.2, 3.0);
            let mut m = [0.0; 16];
            for (dst, (row, ti)) in m.chunks_mut(4).zip(f.iter().zip(t)) {
                for (d, v) in dst.iter_mut().zip(row) {
                    *d = s * v;
                }
                if let Some(d) = dst.get_mut(3) {
                    *d = ti;
                }
            }
            let last = if rng.chance(0.3) {
                // Projective row.
                [
                    rng.uniform(-0.01, 0.01),
                    rng.uniform(-0.01, 0.01),
                    rng.uniform(-0.01, 0.01),
                    1.0,
                ]
            } else {
                [0.0, 0.0, 0.0, 1.0]
            };
            if let Some(dst) = m.get_mut(12..) {
                dst.copy_from_slice(&last);
            }
            Inputs::Transform { crv: crv(c), m }
        }
        8 => Inputs::MinMax { crv: crv(c) },
        9 => Inputs::Line {
            p: rng.point3(-10.0, 10.0),
            v: rng.point3(-10.0, 10.0),
        },
        10 => Inputs::Scale {
            crv: crv(c),
            c: rng.point3(-10.0, 10.0),
            f: rng.point3(-3.0, 3.0),
        },
        11 => Inputs::ScaleCpts {
            crv: crv(c),
            f: rng.uniform(-3.0, 3.0),
        },
        12 => Inputs::Translate {
            crv: crv(c),
            t: rng.point3(-10.0, 10.0),
        },
        13 => {
            let n = rng.point3(-1.0, 1.0);
            let e = if rng.chance(0.05) {
                // Parallel to the plane.
                [n[1], -n[0], 0.0]
            } else {
                rng.point3(-20.0, 20.0)
            };
            Inputs::Project {
                crv: crv(c),
                o: rng.point3(-5.0, 5.0),
                n,
                e,
                perspective: rng.chance(0.5),
                inplace: rng.chance(0.3),
            }
        }
        14 => Inputs::Reverse {
            crv: crv(c),
            inplace: rng.chance(0.5),
        },
        15 => Inputs::BboxDiag { crv: crv(c) },
        16 => Inputs::MaxPos { crv: crv(c) },
        17 => Inputs::LinearSegs {
            crv: crv(c),
            tol: gen_tol(rng),
        },
        18 => Inputs::DegenSegs {
            crv: crv(c),
            tol: gen_tol(rng),
        },
        19 => {
            let ul = rng.uniform(-10.0, 10.0);
            let ur = if rng.chance(0.1) { ul } else { ul + rng.uniform(0.01, 20.0) };
            Inputs::Reparam { crv: crv(c), ul, ur }
        }
        20 => Inputs::GetType {
            crv: crv(c),
            tol: gen_tol(rng),
        },
        21 => Inputs::CurvDeriv { crv: crv(c), u, side },
        _ => {
            let n = if rng.chance(0.05) { 3 } else { rng.below(3) as usize };
            Inputs::Closed {
                crv: crv(c),
                n,
                tols: [gen_tol(rng), rng.uniform(0.01, 10.0), gen_tol(rng)],
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.crv_nurb"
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
