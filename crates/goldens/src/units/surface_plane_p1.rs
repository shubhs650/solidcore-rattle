// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.plane_p1`: `SmPlane`, part 1.
//!
//! Ported from upstream `source/SMLib/src/SmPlane.cpp`; checked against its golden.
//! Rust: `solidcore::surface::plane`.
//!
//! A case is a plane construction (`make`) and a program of operations (`ops`) run on
//! that plane in order; the Rust side produces a record of each op's code, status and
//! outputs (statuses `0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust
//! `InvalidInput`, `-1` for a Rust error upstream cannot produce), reported as the
//! values `rec`. A case whose Rust side reaches an unported unit is deferred as a
//! whole.
//!
//! Deferred cases: `CoincidenceCheck` with a surface that is not a plane
//! (`SmSurface::IsPlanar`, `surface.surface_p7`), `DropCurve` falling back to the
//! general `SmSurface::DropCurve` (ported, `intersect.surface_drop_lib_p3`) where that
//! reaches a unit not ported yet, and `GlobalLineIntersect` of a line in the plane meeting the domain in one line
//! parameter (`SmSurface::GlobalLineIntersect`, `surface.surface_p8`).

use serde_json::Value;

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::curve::line::Line;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::global_solver::SolverOperation;
use solidcore::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject, SolutionType};
use solidcore::geom::vector2d::{Point2, Vec2};
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::Surface as NurbSurface;
use solidcore::surface::plane::p1::is_grazing_intersection;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1500;

/// `surface.plane_p1` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

#[derive(Debug, Clone)]
enum MakeIn {
    Bounded {
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: [f64; 2],
        domain: [f64; 4],
    },
    Normal {
        o: [f64; 3],
        n: [f64; 3],
    },
    Canonical {
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
    },
}

impl ::serde::Serialize for MakeIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            MakeIn::Bounded { o, x, y, scale, domain } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 6)?;
                __state.serialize_field("kind", &"bounded")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("scale", scale)?;
                __state.serialize_field("domain", domain)?;
                __state.end()
            }
            MakeIn::Normal { o, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 3)?;
                __state.serialize_field("kind", &"normal")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            MakeIn::Canonical { o, x, y } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("MakeIn", 4)?;
                __state.serialize_field("kind", &"canonical")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for MakeIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bounded", "normal", "canonical"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum MakeIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "bounded" => {
                const __FIELDS: &[&str] = &["o", "x", "y", "scale", "domain"];
                let mut o = None;
                let mut x = None;
                let mut y = None;
                let mut scale = None;
                let mut domain = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Bounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Bounded {
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    scale: ::serde::de::required(scale, "scale")?,
                    domain: ::serde::de::required(domain, "domain")?,
                })
            }
            "normal" => {
                const __FIELDS: &[&str] = &["o", "n"];
                let mut o = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Normal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Normal {
                    o: ::serde::de::required(o, "o")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "canonical" => {
                const __FIELDS: &[&str] = &["o", "x", "y"];
                let mut o = None;
                let mut x = None;
                let mut y = None;
                for __entry in ::serde::de::fields(__content, "struct variant MakeIn::Canonical", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        _ => {}
                    }
                }
                Ok(MakeIn::Canonical {
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone, Copy)]
enum DomIn {
    Step,
    Natural,
    Explicit([f64; 4]),
}

impl ::serde::Serialize for DomIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DomIn::Step => __serializer.serialize_unit_variant("DomIn", 0, "step"),
            DomIn::Natural => __serializer.serialize_unit_variant("DomIn", 1, "natural"),
            DomIn::Explicit(__field0) => __serializer.serialize_newtype_variant("DomIn", 2, "explicit", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DomIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["step", "natural", "explicit"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "step" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DomIn::Step)
            }
            "natural" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DomIn::Natural)
            }
            "explicit" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(DomIn::Explicit(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
struct BSplineCurveIn {
    dim: u32,
    p: usize,
    /// `[x, y, z, w]`; `w` = `null` for a non-rational point.
    cpts: Vec<[Option<f64>; 4]>,
    knots: Vec<f64>,
}

impl ::serde::Serialize for BSplineCurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineCurveIn", 4)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineCurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "p", "cpts", "knots"];
        let mut dim = None;
        let mut p = None;
        let mut cpts = None;
        let mut knots = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineCurveIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                _ => {}
            }
        }
        Ok(BSplineCurveIn {
            dim: ::serde::de::required(dim, "dim")?,
            p: ::serde::de::required(p, "p")?,
            cpts: ::serde::de::required(cpts, "cpts")?,
            knots: ::serde::de::required(knots, "knots")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "p", "cpts", "knots"]))
    }
}

#[derive(Debug, Clone)]
enum CurveIn {
    Segment { a: [f64; 3], b: [f64; 3] },
    BSpline(BSplineCurveIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Segment { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CurveIn", 3)?;
                __state.serialize_field("kind", &"segment")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            CurveIn::BSpline(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "CurveIn", "BSpline", "kind", "b_spline", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["segment", "b_spline"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum CurveIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "segment" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant CurveIn::Segment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(CurveIn::Segment {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "b_spline" => {
                Ok(CurveIn::BSpline(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct BSplineSurfaceIn {
    p: usize,
    q: usize,
    /// Rows (u index) of `[x, y, z, w]`; `w` = `null` for a non-rational point.
    net: Vec<Vec<[Option<f64>; 4]>>,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl ::serde::Serialize for BSplineSurfaceIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineSurfaceIn", 5)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineSurfaceIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["p", "q", "net", "u", "v"];
        let mut p = None;
        let mut q = None;
        let mut net = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineSurfaceIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                _ => {}
            }
        }
        Ok(BSplineSurfaceIn {
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            net: ::serde::de::required(net, "net")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["p", "q", "net", "u", "v"]))
    }
}

#[derive(Debug, Clone)]
enum SurfaceIn {
    Plane { make: MakeIn },
    BSpline(BSplineSurfaceIn),
}

impl ::serde::Serialize for SurfaceIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SurfaceIn::Plane { make } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SurfaceIn", 2)?;
                __state.serialize_field("kind", &"plane")?;
                __state.serialize_field("make", make)?;
                __state.end()
            }
            SurfaceIn::BSpline(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "SurfaceIn", "BSpline", "kind", "b_spline", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SurfaceIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["plane", "b_spline"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum SurfaceIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "plane" => {
                const __FIELDS: &[&str] = &["make"];
                let mut make = None;
                for __entry in ::serde::de::fields(__content, "struct variant SurfaceIn::Plane", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "make" => ::serde::de::set(&mut make, "make", __value)?,
                        _ => {}
                    }
                }
                Ok(SurfaceIn::Plane {
                    make: ::serde::de::required(make, "make")?,
                })
            }
            "b_spline" => {
                Ok(SurfaceIn::BSpline(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    State,
    Evaluate {
        uv: [f64; 2],
        hu: usize,
        hv: usize,
        upper: bool,
    },
    EvalPoint {
        uv: [f64; 2],
    },
    EvalFast {
        uv: [f64; 2],
    },
    Normal {
        uv: [f64; 2],
    },
    Project {
        p: [f64; 3],
    },
    Queries {
        uv: [f64; 2],
    },
    KindOf {
        t: u32,
    },
    Adjust {
        dom: DomIn,
    },
    MakeNurb,
    Reparam {
        dom: DomIn,
    },
    Toggle,
    Rebuild,
    Drop {
        dom: DomIn,
        sop: u8,
        p: [f64; 3],
        tol: f64,
        target: Option<f64>,
    },
    Line {
        dom: DomIn,
        p: [f64; 3],
        v: [f64; 3],
        ivl: Option<[f64; 2]>,
        ray: bool,
        tol: f64,
    },
    TrimLine {
        dom: DomIn,
        a: [f64; 3],
        b: [f64; 3],
        tol: f64,
    },
    Iso {
        v_dir: bool,
        iso: f64,
        domain: Option<[f64; 4]>,
        want_uv: bool,
    },
    DropCurve {
        dom: DomIn,
        curve: CurveIn,
        ivl: Option<[f64; 2]>,
        tol: f64,
        keep_all: bool,
        creating: bool,
    },
    Coincidence {
        other: SurfaceIn,
        tol: f64,
        whole: bool,
    },
    Eq {
        other: MakeIn,
    },
    Copy,
    Grazing {
        curve: CurveIn,
        t: f64,
        line: [[f64; 3]; 2],
        s: f64,
    },
    Inherited {
        v: [f64; 3],
    },
    Reverse {
        v_dir: bool,
    },
    Swap,
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::State => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"state")?;
                __state.end()
            }
            OpIn::Evaluate { uv, hu, hv, upper } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"evaluate")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("hu", hu)?;
                __state.serialize_field("hv", hv)?;
                __state.serialize_field("upper", upper)?;
                __state.end()
            }
            OpIn::EvalPoint { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eval_point")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::EvalFast { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eval_fast")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::Normal { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"normal")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::Project { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"project")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            OpIn::Queries { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"queries")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::KindOf { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"kind_of")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Adjust { dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"adjust")?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            OpIn::MakeNurb => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"make_nurb")?;
                __state.end()
            }
            OpIn::Reparam { dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"reparam")?;
                __state.serialize_field("dom", dom)?;
                __state.end()
            }
            OpIn::Toggle => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"toggle")?;
                __state.end()
            }
            OpIn::Rebuild => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"rebuild")?;
                __state.end()
            }
            OpIn::Drop { dom, sop, p, tol, target } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5 + usize::from(!Option::is_none(target)))?;
                __state.serialize_field("op", &"drop")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                if !Option::is_none(target) {
                    __state.serialize_field("target", target)?;
                }
                __state.end()
            }
            OpIn::Line { dom, p, v, ivl, ray, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6 + usize::from(!Option::is_none(ivl)))?;
                __state.serialize_field("op", &"line")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                if !Option::is_none(ivl) {
                    __state.serialize_field("ivl", ivl)?;
                }
                __state.serialize_field("ray", ray)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::TrimLine { dom, a, b, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"trim_line")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Iso { v_dir, iso, domain, want_uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4 + usize::from(!Option::is_none(domain)))?;
                __state.serialize_field("op", &"iso")?;
                __state.serialize_field("v_dir", v_dir)?;
                __state.serialize_field("iso", iso)?;
                if !Option::is_none(domain) {
                    __state.serialize_field("domain", domain)?;
                }
                __state.serialize_field("want_uv", want_uv)?;
                __state.end()
            }
            OpIn::DropCurve { dom, curve, ivl, tol, keep_all, creating } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6 + usize::from(!Option::is_none(ivl)))?;
                __state.serialize_field("op", &"drop_curve")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("curve", curve)?;
                if !Option::is_none(ivl) {
                    __state.serialize_field("ivl", ivl)?;
                }
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("keep_all", keep_all)?;
                __state.serialize_field("creating", creating)?;
                __state.end()
            }
            OpIn::Coincidence { other, tol, whole } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"coincidence")?;
                __state.serialize_field("other", other)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("whole", whole)?;
                __state.end()
            }
            OpIn::Eq { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eq")?;
                __state.serialize_field("other", other)?;
                __state.end()
            }
            OpIn::Copy => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"copy")?;
                __state.end()
            }
            OpIn::Grazing { curve, t, line, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"grazing")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("line", line)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            OpIn::Inherited { v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"inherited")?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::Reverse { v_dir } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"reverse")?;
                __state.serialize_field("v_dir", v_dir)?;
                __state.end()
            }
            OpIn::Swap => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"swap")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["state", "evaluate", "eval_point", "eval_fast", "normal", "project", "queries", "kind_of", "adjust", "make_nurb", "reparam", "toggle", "rebuild", "drop", "line", "trim_line", "iso", "drop_curve", "coincidence", "eq", "copy", "grazing", "inherited", "reverse", "swap"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "state" => Ok(OpIn::State),
            "evaluate" => {
                const __FIELDS: &[&str] = &["uv", "hu", "hv", "upper"];
                let mut uv = None;
                let mut hu = None;
                let mut hv = None;
                let mut upper = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Evaluate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "hu" => ::serde::de::set(&mut hu, "hu", __value)?,
                        "hv" => ::serde::de::set(&mut hv, "hv", __value)?,
                        "upper" => ::serde::de::set(&mut upper, "upper", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Evaluate {
                    uv: ::serde::de::required(uv, "uv")?,
                    hu: ::serde::de::required(hu, "hu")?,
                    hv: ::serde::de::required(hv, "hv")?,
                    upper: upper.unwrap_or_default(),
                })
            }
            "eval_point" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvalPoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvalPoint {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "eval_fast" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvalFast", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvalFast {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "normal" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Normal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Normal {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "project" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Project", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Project {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "queries" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Queries", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Queries {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "kind_of" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::KindOf", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::KindOf {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "adjust" => {
                const __FIELDS: &[&str] = &["dom"];
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Adjust", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Adjust {
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "make_nurb" => Ok(OpIn::MakeNurb),
            "reparam" => {
                const __FIELDS: &[&str] = &["dom"];
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Reparam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Reparam {
                    dom: ::serde::de::required(dom, "dom")?,
                })
            }
            "toggle" => Ok(OpIn::Toggle),
            "rebuild" => Ok(OpIn::Rebuild),
            "drop" => {
                const __FIELDS: &[&str] = &["dom", "sop", "p", "tol", "target"];
                let mut dom = None;
                let mut sop = None;
                let mut p = None;
                let mut tol = None;
                let mut target = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Drop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "target" => ::serde::de::set(&mut target, "target", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Drop {
                    dom: ::serde::de::required(dom, "dom")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    target: target.unwrap_or_default(),
                })
            }
            "line" => {
                const __FIELDS: &[&str] = &["dom", "p", "v", "ivl", "ray", "tol"];
                let mut dom = None;
                let mut p = None;
                let mut v = None;
                let mut ivl = None;
                let mut ray = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "ray" => ::serde::de::set(&mut ray, "ray", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Line {
                    dom: ::serde::de::required(dom, "dom")?,
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                    ivl: ivl.unwrap_or_default(),
                    ray: ray.unwrap_or_default(),
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "trim_line" => {
                const __FIELDS: &[&str] = &["dom", "a", "b", "tol"];
                let mut dom = None;
                let mut a = None;
                let mut b = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::TrimLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::TrimLine {
                    dom: ::serde::de::required(dom, "dom")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "iso" => {
                const __FIELDS: &[&str] = &["v_dir", "iso", "domain", "want_uv"];
                let mut v_dir = None;
                let mut iso = None;
                let mut domain = None;
                let mut want_uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Iso", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "v_dir" => ::serde::de::set(&mut v_dir, "v_dir", __value)?,
                        "iso" => ::serde::de::set(&mut iso, "iso", __value)?,
                        "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                        "want_uv" => ::serde::de::set(&mut want_uv, "want_uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Iso {
                    v_dir: v_dir.unwrap_or_default(),
                    iso: ::serde::de::required(iso, "iso")?,
                    domain: domain.unwrap_or_default(),
                    want_uv: want_uv.unwrap_or_default(),
                })
            }
            "drop_curve" => {
                const __FIELDS: &[&str] = &["dom", "curve", "ivl", "tol", "keep_all", "creating"];
                let mut dom = None;
                let mut curve = None;
                let mut ivl = None;
                let mut tol = None;
                let mut keep_all = None;
                let mut creating = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::DropCurve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "keep_all" => ::serde::de::set(&mut keep_all, "keep_all", __value)?,
                        "creating" => ::serde::de::set(&mut creating, "creating", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::DropCurve {
                    dom: ::serde::de::required(dom, "dom")?,
                    curve: ::serde::de::required(curve, "curve")?,
                    ivl: ivl.unwrap_or_default(),
                    tol: ::serde::de::required(tol, "tol")?,
                    keep_all: keep_all.unwrap_or_default(),
                    creating: creating.unwrap_or_default(),
                })
            }
            "coincidence" => {
                const __FIELDS: &[&str] = &["other", "tol", "whole"];
                let mut other = None;
                let mut tol = None;
                let mut whole = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Coincidence", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "whole" => ::serde::de::set(&mut whole, "whole", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Coincidence {
                    other: ::serde::de::required(other, "other")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    whole: whole.unwrap_or_default(),
                })
            }
            "eq" => {
                const __FIELDS: &[&str] = &["other"];
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Eq", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Eq {
                    other: ::serde::de::required(other, "other")?,
                })
            }
            "copy" => Ok(OpIn::Copy),
            "grazing" => {
                const __FIELDS: &[&str] = &["curve", "t", "line", "s"];
                let mut curve = None;
                let mut t = None;
                let mut line = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Grazing", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "line" => ::serde::de::set(&mut line, "line", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Grazing {
                    curve: ::serde::de::required(curve, "curve")?,
                    t: ::serde::de::required(t, "t")?,
                    line: ::serde::de::required(line, "line")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "inherited" => {
                const __FIELDS: &[&str] = &["v"];
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Inherited", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Inherited {
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "reverse" => {
                const __FIELDS: &[&str] = &["v_dir"];
                let mut v_dir = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Reverse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "v_dir" => ::serde::de::set(&mut v_dir, "v_dir", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Reverse {
                    v_dir: v_dir.unwrap_or_default(),
                })
            }
            "swap" => Ok(OpIn::Swap),
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    make: MakeIn,
    ops: Vec<OpIn>,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 2)?;
        __state.serialize_field("make", &self.make)?;
        __state.serialize_field("ops", &self.ops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["make", "ops"];
        let mut make = None;
        let mut ops = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "make" => ::serde::de::set(&mut make, "make", __value)?,
                "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            make: ::serde::de::required(make, "make")?,
            ops: ::serde::de::required(ops, "ops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["make", "ops"]))
    }
}

fn weight(w: Option<f64>) -> f64 {
    w.unwrap_or(NOW)
}

fn to_output(rec: Vec<f64>) -> Output {
    Output::new().values("rec", rec)
}

// ---- Rust side --------------------------------------------------------------------

/// The solution handle of plane A (`0`).
#[derive(Debug, Clone, Copy, PartialEq)]
struct H(i64);

impl SolutionObject for H {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

fn p2(p: [f64; 2]) -> Point2 {
    Point2::new(p[0], p[1])
}

fn ext(d: [f64; 4]) -> Extent2d {
    Extent2d::from_bounds(d[0], d[1], d[2], d[3])
}

fn b(x: bool) -> f64 {
    if x {
        1.0
    } else {
        0.0
    }
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// A failed Rust operation: the whole case is deferred, or the harness failed.
enum Fail {
    Deferred(Box<Output>),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// `Ok(v)`, an op status (pushed, `None`), or a deferral.
fn st<T>(o: &mut Vec<f64>, r: solidcore::Result<T>) -> Result<Option<T>, Fail> {
    match r {
        Ok(v) => {
            o.push(0.0);
            Ok(Some(v))
        }
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return Err(Fail::Deferred(Box::new(d)));
            }
            o.push(status(&e));
            Ok(None)
        }
    }
}

fn put_vec(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_uv(o: &mut Vec<f64>, v: Vec2) {
    o.extend([v.x, v.y]);
}

fn put_dom(o: &mut Vec<f64>, e: &Extent2d) {
    o.extend([e.min().x, e.min().y, e.max().x, e.max().y]);
}

fn put_ivl(o: &mut Vec<f64>, e: &Extent1d) {
    o.extend([e.min(), e.max()]);
}

fn put_chars(o: &mut Vec<f64>, s: &str) {
    o.extend(s.bytes().map(f64::from));
}

fn put_surface_nurb(o: &mut Vec<f64>, s: Option<&NurbSurface>) {
    let Some(sur) = s else {
        o.push(0.0);
        return;
    };
    o.extend([
        1.0,
        sur.n() as f64,
        sur.m() as f64,
        sur.p() as f64,
        sur.q() as f64,
        sur.r() as f64,
        sur.s() as f64,
    ]);
    for row in sur.rows() {
        for c in row {
            o.extend([c.x, c.y, c.z, c.w]);
        }
    }
    o.extend_from_slice(sur.u_knots());
    o.extend_from_slice(sur.v_knots());
}

fn put_state(o: &mut Vec<f64>, a: &Plane) {
    let pos = a.position();
    o.push(a.type_code() as f64);
    put_vec(o, pos.origin());
    put_vec(o, pos.x_axis());
    put_vec(o, pos.y_axis());
    put_vec(o, pos.z_axis());
    put_dom(o, &a.step_uv_domain());
    put_uv(o, a.uv_scale());
    let base = a.base();
    o.extend([
        b(base.is_out_of_bounds_enabled()),
        f64::from(base.knot_type() as i32),
        f64::from(base.form() as i32),
    ]);
    o.push(b(base.gw_nurb().is_some()));
    match a.base_with_nurb() {
        Ok(w) => put_surface_nurb(o, w.gw_nurb()),
        Err(_) => o.push(0.0),
    }
}

fn put_curve_nurb(o: &mut Vec<f64>, c: &BSplineCurve) {
    o.extend([f64::from(c.knot_type() as i32), f64::from(c.form() as i32)]);
    match c.gw_nurb() {
        None => o.push(0.0),
        Some(cur) => {
            o.extend([1.0, cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
            for p in cur.cpts() {
                o.extend([p.x, p.y, p.z, p.w]);
            }
            o.extend_from_slice(cur.knots());
        }
    }
}

fn put_curve(o: &mut Vec<f64>, c: &Curve) -> Result<(), Fail> {
    o.extend([c.type_code() as f64, c.dim() as f64]);
    match c.kind() {
        CurveKind::Line(l) => {
            put_vec(o, l.line_point());
            put_vec(o, l.line_vector());
            put_ivl(o, &l.step_interval());
            o.extend([l.line_scale(), b(l.inside_out())]);
            put_curve_nurb(o, l.base());
        }
        CurveKind::BSpline(bs) => put_curve_nurb(o, bs),
        _ => return Err(Fail::Harness(harness("unexpected curve kind"))),
    }
    put_ivl(o, &c.natural_interval());
    Ok(())
}

fn put_sols(o: &mut Vec<f64>, sols: &SolutionArray<H>) {
    o.push(sols.len() as f64);
    for s in sols.as_slice() {
        let obj0 = if s.num_objects > 0 {
            s.objects.first().copied().flatten().map_or(-1.0, |h| h.0 as f64)
        } else {
            -1.0
        };
        o.extend([
            f64::from(s.solution_type as i32),
            s.num_variables as f64,
            s.num_objects as f64,
            obj0,
            s.start.solution_value,
        ]);
        for k in 0..3 {
            o.push(if k < s.num_variables {
                s.start.parameters.get(k).copied().unwrap_or(0.0)
            } else {
                0.0
            });
        }
        let range = s.solution_type == SolutionType::RangeOfValues;
        o.push(if range { s.end.solution_value } else { 0.0 });
        for k in 0..3 {
            o.push(if range && k < s.num_variables {
                s.end.parameters.get(k).copied().unwrap_or(0.0)
            } else {
                0.0
            });
        }
    }
}

/// Builds a plane; `Err(status)` when the construction fails.
fn rust_make(m: &MakeIn) -> Result<Result<Plane, f64>, Fail> {
    Ok(match m {
        MakeIn::Bounded {
            o,
            x,
            y,
            scale,
            domain,
        } => Ok(Plane::new(
            v3(*o),
            v3(*x),
            v3(*y),
            Vec2::new(scale[0], scale[1]),
            &ext(*domain),
        )),
        MakeIn::Normal { o, n } => Ok(Plane::from_normal(v3(*o), v3(*n))),
        MakeIn::Canonical { o, x, y } => {
            let frame = Axis2Placement::new(v3(*o), v3(*x), v3(*y));
            match Plane::create_canonical(&frame) {
                Ok(p) => Ok(p),
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Err(Fail::Deferred(Box::new(d)));
                    }
                    Err(status(&e))
                }
            }
        }
    })
}

fn other_plane(m: &MakeIn) -> Result<Plane, Fail> {
    rust_make(m)?.map_err(|_| Fail::Harness(harness("other plane construction failed")))
}

fn dom_of(a: &Plane, d: DomIn) -> Extent2d {
    match d {
        DomIn::Step => a.step_uv_domain(),
        DomIn::Natural => a.natural_uv_domain(),
        DomIn::Explicit(v) => ext(v),
    }
}

fn rust_curve(c: &CurveIn) -> Result<Curve, Fail> {
    match c {
        CurveIn::Segment { a, b } => Line::create_line_segment(3, v3(*a), v3(*b), None)
            .map(Curve::from)
            .map_err(|e| Fail::Harness(harness(format!("segment: {e}")))),
        CurveIn::BSpline(d) => {
            let pw: Vec<CPoint> = d
                .cpts
                .iter()
                .map(|q| CPoint {
                    x: q[0].unwrap_or(f64::NAN),
                    y: q[1].unwrap_or(f64::NAN),
                    z: q[2].unwrap_or(f64::NAN),
                    w: weight(q[3]),
                })
                .collect();
            let n = pw.len().checked_sub(1).ok_or_else(|| harness("empty B-spline"))?;
            let m = d.knots.len().checked_sub(1).ok_or_else(|| harness("no knots"))?;
            BSplineCurve::from_data(u64::from(d.dim), n, m, d.p, &pw, &d.knots)
                .map(Curve::from)
                .map_err(|e| Fail::Harness(harness(format!("B-spline: {e}"))))
        }
    }
}

fn rust_surface(s: &SurfaceIn) -> Result<Surface, Fail> {
    match s {
        SurfaceIn::Plane { make } => Ok(Surface::from(other_plane(make)?)),
        SurfaceIn::BSpline(d) => {
            let net = d
                .net
                .iter()
                .map(|r| {
                    r.iter()
                        .map(|c| {
                            CPoint::new(
                                c[0].unwrap_or(f64::NAN),
                                c[1].unwrap_or(f64::NAN),
                                c[2].unwrap_or(f64::NAN),
                                weight(c[3]),
                            )
                        })
                        .collect()
                })
                .collect();
            let sur = NurbSurface::new(net, d.p, d.q, d.u.clone(), d.v.clone())
                .map_err(|e| harness(format!("surface: {e}")))?;
            Ok(Surface::from(BSplineSurface::from_nurb(sur, false)))
        }
    }
}

fn sop(code: u8) -> Result<SolverOperation, HarnessError> {
    SolverOperation::from_code(i32::from(code)).ok_or_else(|| harness("solver operation"))
}

fn dir(v_dir: bool) -> SurfParamType {
    if v_dir {
        SurfParamType::V
    } else {
        SurfParamType::U
    }
}

fn rust_op(k: &Kernel, op: &OpIn, a: &mut Plane, o: &mut Vec<f64>) -> Result<(), Fail> {
    match op {
        OpIn::State => {
            o.push(0.0);
            put_state(o, a);
        }
        OpIn::Evaluate { uv, hu, hv, upper } => {
            if let Some(d) = st(o, a.evaluate(p2(*uv), *hu, *hv, *upper))? {
                for row in &d {
                    for v in row {
                        put_vec(o, *v);
                    }
                }
            }
        }
        OpIn::EvalPoint { uv } => {
            o.push(0.0);
            put_vec(o, a.evaluate_point(p2(*uv)));
        }
        OpIn::EvalFast { uv } => {
            o.push(0.0);
            put_vec(o, a.evaluate_point_fast(p2(*uv)));
        }
        OpIn::Normal { .. } => {
            o.push(0.0);
            put_vec(o, a.evaluate_normal());
        }
        OpIn::Project { p } => {
            o.push(0.0);
            put_uv(o, a.project_point_to_uv_domain(v3(*p)));
        }
        OpIn::Queries { .. } => {
            o.push(0.0);
            o.push(b(a.is_bounded()));
            let (pp, pn, dev) = a.is_planar();
            o.push(1.0);
            put_vec(o, pp);
            put_vec(o, pn);
            o.push(dev);
            let (seam, sd) = a.is_on_seam();
            o.extend([b(seam), f64::from(sd as i32), 0.0]);
            let (closed, ct) = a.is_closed();
            o.extend([b(closed), f64::from(ct as i32)]);
            let (s1, d1) = a.is_singularity();
            o.extend([b(s1), f64::from(d1 as i32)]);
            let (s2, d2) = a.is_singularity_with_poles();
            o.extend([b(s2), f64::from(d2 as i32)]);
            o.push(a.type_code() as f64);
            put_chars(o, a.type_string());
            o.push(-1.0);
            put_chars(o, a.class_string());
        }
        OpIn::KindOf { t } => {
            if let Some(x) = st(o, a.is_kind_of(i64::from(*t)))? {
                o.push(b(x));
            }
        }
        OpIn::Adjust { dom } => {
            let d = dom_of(a, *dom);
            st(o, a.adjust_step_uv_domain(&d))?;
        }
        OpIn::MakeNurb => {
            st(o, a.make_nurb())?;
        }
        OpIn::Reparam { dom } => {
            let d = dom_of(a, *dom);
            st(o, a.reparameterize(&d))?;
        }
        OpIn::Toggle => {
            a.toggle_swap_uv_bit();
            o.push(0.0);
        }
        OpIn::Rebuild => {
            st(o, a.rebuild_step_from_nurb_parameters())?;
        }
        OpIn::Drop {
            dom,
            sop: code,
            p,
            tol,
            target,
        } => {
            let d = dom_of(a, *dom);
            let r = a.drop_point_fast(&d, sop(*code)?, v3(*p), *tol, *target, Some(H(0)));
            if let Some(sols) = st(o, r)? {
                put_sols(o, &sols);
            }
        }
        OpIn::Line {
            dom,
            p,
            v,
            ivl,
            ray,
            tol,
        } => {
            let d = dom_of(a, *dom);
            let i = ivl.map(|[x, y]| Extent1d::from_min_max(x, y));
            let r = a.global_line_intersect::<H>(
                &Kernel::default(),
                H(0),
                &d,
                v3(*p),
                v3(*v),
                i.as_ref(),
                *ray,
                *tol,
            );
            if let Some(sols) = st(o, r)? {
                put_sols(o, &sols);
            }
        }
        OpIn::TrimLine { dom, a: p0, b: p1, tol } => {
            let d = dom_of(a, *dom);
            o.push(0.0);
            match a.trim_plane_line_to_plane_domain(&d, v3(*p0), v3(*p1), *tol) {
                Some((t0, t1)) => {
                    o.push(1.0);
                    put_vec(o, t0);
                    put_vec(o, t1);
                }
                None => o.push(0.0),
            }
        }
        OpIn::Iso {
            v_dir,
            iso,
            domain,
            want_uv,
        } => {
            let d = domain.map(ext);
            let r = a.create_iso_parametric_curve(dir(*v_dir), *iso, d.as_ref(), *want_uv);
            if let Some(c) = st(o, r)? {
                put_curve(o, &Curve::from(c.curve))?;
                o.push(c.max_gap_3d);
                match &c.uv_iso_curve {
                    Some(uv) => {
                        o.push(1.0);
                        put_curve(o, uv)?;
                    }
                    None => o.push(0.0),
                }
            }
        }
        OpIn::DropCurve {
            dom,
            curve,
            ivl,
            tol,
            keep_all,
            creating,
        } => {
            let d = dom_of(a, *dom);
            let c = rust_curve(curve)?;
            let i = ivl.map_or_else(|| c.natural_interval(), |[x, y]| Extent1d::from_min_max(x, y));
            let r = a.drop_curve(k, &d, &c, &i, *tol, *keep_all, *creating, None);
            if let Some(res) = st(o, r)? {
                o.extend([
                    res.max_drop_to_surf,
                    res.max_approx_dev,
                    res.uv_curves.len() as f64,
                ]);
                for c in &res.uv_curves {
                    put_curve(o, c)?;
                }
            }
        }
        OpIn::Coincidence { other, tol, whole } => {
            let s = rust_surface(other)?;
            if let Some(c) = st(o, a.coincidence_check(k, &s, *tol, *whole))? {
                o.extend([b(c.are_coincident), c.max_distance]);
            }
        }
        OpIn::Eq { other } => {
            let q = other_plane(other)?;
            o.push(0.0);
            o.push(b(a.approx_eq(&q)));
        }
        OpIn::Copy => {
            o.push(0.0);
            put_state(o, &a.copy());
        }
        OpIn::Grazing { curve, t, line, s } => {
            let c = rust_curve(curve)?;
            let l = Line::create_line_segment(3, v3(line[0]), v3(line[1]), None)
                .map_err(|e| harness(format!("segment: {e}")))?;
            if let Some(g) = st(o, is_grazing_intersection(k, &c, *t, &l, *s))? {
                o.push(b(g));
            }
        }
        OpIn::Inherited { v } => {
            let s = Surface::from(a.clone());
            o.push(0.0);
            put_dom(o, &s.natural_uv_domain_with_nurb(k).map_err(|e| HarnessError::new(e.to_string()))?);
            let max = s
                .max_analytic_domain(k)
                .map_err(|e| harness(format!("max analytic domain: {e}")))?;
            put_dom(o, &max);
            o.push(b(s.is_bilinear(k)));
            let par = s
                .is_parallel_to_vector(k, v3(*v))
                .map_err(|e| harness(format!("parallel: {e}")))?;
            o.push(b(par));
            o.extend([
                s.degree(SurfParamType::U) as f64,
                s.degree(SurfParamType::V) as f64,
                s.number_control_points(k, SurfParamType::U) as f64,
                s.number_control_points(k, SurfParamType::V) as f64,
            ]);
        }
        OpIn::Reverse { v_dir } => {
            st(o, a.reverse(dir(*v_dir)))?;
        }
        OpIn::Swap => {
            st(o, a.swap_uv())?;
        }
    }
    Ok(())
}

/// The op's code in the record.
fn op_code(op: &OpIn) -> f64 {
    let code: u8 = match op {
        OpIn::State => 1,
        OpIn::Evaluate { .. } => 2,
        OpIn::EvalPoint { .. } => 3,
        OpIn::EvalFast { .. } => 4,
        OpIn::Normal { .. } => 5,
        OpIn::Project { .. } => 6,
        OpIn::Queries { .. } => 7,
        OpIn::KindOf { .. } => 8,
        OpIn::Adjust { .. } => 9,
        OpIn::MakeNurb => 10,
        OpIn::Reparam { .. } => 11,
        OpIn::Toggle => 12,
        OpIn::Rebuild => 13,
        OpIn::Drop { .. } => 14,
        OpIn::Line { .. } => 15,
        OpIn::TrimLine { .. } => 16,
        OpIn::Iso { .. } => 17,
        OpIn::DropCurve { .. } => 18,
        OpIn::Coincidence { .. } => 19,
        OpIn::Eq { .. } => 20,
        OpIn::Copy => 21,
        OpIn::Grazing { .. } => 22,
        OpIn::Inherited { .. } => 23,
        OpIn::Reverse { .. } => 24,
        OpIn::Swap => 25,
    };
    f64::from(code)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    Ok(match planed(i)? {
        Ok((mut o, a)) => {
            put_state(&mut o, &a);
            to_output(o)
        }
        Err(o) => o,
    })
}

/// The plane of `i.make` after `i.ops` and the record so far (without the closing
/// state), or the output of a case that ends before (a failed make, a deferred op).
fn planed(i: &Inputs) -> Result<Result<(Vec<f64>, Plane), Output>, HarnessError> {
    let k = Kernel::default();
    let mut o = Vec::new();
    let made = match rust_make(&i.make) {
        Ok(m) => m,
        Err(Fail::Deferred(d)) => return Ok(Err(*d)),
        Err(Fail::Harness(e)) => return Err(e),
    };
    let mut a = match made {
        Ok(p) => {
            o.push(0.0);
            p
        }
        Err(s) => {
            o.push(s);
            return Ok(Err(to_output(o)));
        }
    };
    for op in &i.ops {
        o.push(op_code(op));
        match rust_op(&k, op, &mut a, &mut o) {
            Ok(()) => {}
            Err(Fail::Deferred(d)) => return Ok(Err(*d)),
            Err(Fail::Harness(e)) => return Err(e),
        }
    }
    Ok(Ok((o, a)))
}

/// The case's plane after its ops as a one-face sheet over its natural UV domain,
/// labelled `plane` (for `examples/case_smb.rs`).
///
/// # Errors
///
/// The case's inputs are bad, it ends before the ops finish, or the plane's domain is
/// unbounded (a plane made from a normal or a frame).
pub fn result_breps(case: &Case) -> Result<super::surface_surface_p2::Drawn, HarnessError> {
    let Ok((_, a)) = planed(&case.parse()?)? else {
        return Err(harness(format!(
            "case {}: cannot be drawn: it ends before its ops finish",
            case.name
        )));
    };
    let mut k = Kernel::default();
    let dom = a.natural_uv_domain();
    let b = super::surface_surface_p2::sheet(&mut k, Surface::from(a), &dom)
        .map_err(|e| harness(format!("case {}: {e}", case.name)))?;
    Ok((k, vec![("plane", b)]))
}

// ---- generated cases --------------------------------------------------------------

/// One of `xs`, uniformly.
fn pick<T: Copy + Default>(rng: &mut Rng, xs: &[T]) -> T {
    let i = rng.below(xs.len() as u64) as usize;
    xs.get(i).copied().unwrap_or_default()
}

fn coord(rng: &mut Rng) -> f64 {
    // coordinates on a coarse grid sometimes, so coincidences happen
    if rng.chance(0.3) {
        rng.range_i64(-4, 4) as f64
    } else {
        rng.uniform(-10.0, 10.0)
    }
}

fn pt(rng: &mut Rng) -> [f64; 3] {
    [coord(rng), coord(rng), coord(rng)]
}

fn unit_dir(rng: &mut Rng) -> [f64; 3] {
    if rng.chance(0.3) {
        // axis aligned
        let mut d = [0.0; 3];
        let i = rng.below(3) as usize;
        if let Some(c) = d.get_mut(i) {
            *c = if rng.chance(0.5) { 1.0 } else { -1.0 };
        }
        return d;
    }
    loop {
        let d = rng.point3(-1.0, 1.0);
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if l > 0.2 {
            return [d[0] / l, d[1] / l, d[2] / l];
        }
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

/// An orthonormal pair (sometimes perturbed, sometimes not unit length).
fn frame(rng: &mut Rng) -> ([f64; 3], [f64; 3]) {
    let x = unit_dir(rng);
    let mut t = unit_dir(rng);
    while cross(x, t).iter().map(|c| c * c).sum::<f64>() < 0.05 {
        t = unit_dir(rng);
    }
    let z = norm(cross(x, t));
    let y = cross(z, x);
    let mut x = x;
    let mut y = y;
    if rng.chance(0.15) {
        // not unit length
        let s = rng.uniform(0.5, 3.0);
        x = [x[0] * s, x[1] * s, x[2] * s];
    }
    if rng.chance(0.1) {
        // not perpendicular
        let e = rng.uniform(-0.3, 0.3);
        y = [y[0] + e * x[0], y[1] + e * x[1], y[2] + e * x[2]];
    }
    (x, y)
}

fn gen_domain(rng: &mut Rng) -> [f64; 4] {
    let u0 = if rng.chance(0.4) { 0.0 } else { rng.uniform(-5.0, 5.0) };
    let v0 = if rng.chance(0.4) { 0.0 } else { rng.uniform(-5.0, 5.0) };
    let du = if rng.chance(0.3) { 1.0 } else { rng.uniform(0.1, 8.0) };
    let dv = if rng.chance(0.3) { 1.0 } else { rng.uniform(0.1, 8.0) };
    [u0, v0, u0 + du, v0 + dv]
}

fn gen_make(rng: &mut Rng) -> MakeIn {
    let r = rng.below(10);
    if r < 7 {
        let (x, y) = frame(rng);
        let scale = if rng.chance(0.4) {
            [1.0, 1.0]
        } else {
            [rng.uniform(0.2, 5.0), rng.uniform(0.2, 5.0)]
        };
        MakeIn::Bounded {
            o: pt(rng),
            x,
            y,
            scale,
            domain: gen_domain(rng),
        }
    } else if r < 9 {
        let n = unit_dir(rng);
        let s = rng.uniform(0.3, 4.0);
        MakeIn::Normal {
            o: pt(rng),
            n: [n[0] * s, n[1] * s, n[2] * s],
        }
    } else {
        let (x, y) = frame(rng);
        MakeIn::Canonical { o: pt(rng), x, y }
    }
}

/// Approximate geometry of a plane block for building nearby inputs.
struct Geo {
    o: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    s: [f64; 2],
    d: [f64; 4],
}

impl Geo {
    fn of(m: &MakeIn) -> Self {
        match m {
            MakeIn::Bounded {
                o,
                x,
                y,
                scale,
                domain,
            } => {
                let xn = norm(*x);
                let z = norm(cross(xn, *y));
                Self {
                    o: *o,
                    x: xn,
                    y: cross(z, xn),
                    s: *scale,
                    d: *domain,
                }
            }
            MakeIn::Normal { o, n } => {
                let z = norm(*n);
                let t = if z[0].abs() < 0.6 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                let x = norm(cross(t, z));
                Self {
                    o: *o,
                    x,
                    y: cross(z, x),
                    s: [1.0, 1.0],
                    d: [-6.0, -6.0, 6.0, 6.0],
                }
            }
            MakeIn::Canonical { o, x, y } => {
                let xn = norm(*x);
                let z = norm(cross(xn, *y));
                Self {
                    o: *o,
                    x: xn,
                    y: cross(z, xn),
                    s: [1.0, 1.0],
                    d: [-6.0, -6.0, 6.0, 6.0],
                }
            }
        }
    }

    fn z(&self) -> [f64; 3] {
        norm(cross(self.x, self.y))
    }

    /// The point at relative `(a, b)` of the domain, `h` off the plane.
    fn at(&self, a: f64, b: f64, h: f64) -> [f64; 3] {
        let u = self.d[0] + a * (self.d[2] - self.d[0]);
        let v = self.d[1] + b * (self.d[3] - self.d[1]);
        let z = self.z();
        let mut p = [0.0; 3];
        for (i, c) in p.iter_mut().enumerate() {
            let g = |w: &[f64; 3]| w.get(i).copied().unwrap_or(0.0);
            *c = g(&self.o) + u * self.s[0] * g(&self.x) + v * self.s[1] * g(&self.y) + h * g(&z);
        }
        p
    }

    fn uv(&self, rng: &mut Rng) -> [f64; 2] {
        let a = rng.uniform(-0.3, 1.3);
        let b = rng.uniform(-0.3, 1.3);
        [
            self.d[0] + a * (self.d[2] - self.d[0]),
            self.d[1] + b * (self.d[3] - self.d[1]),
        ]
    }
}

fn gen_rel(rng: &mut Rng) -> f64 {
    if rng.chance(0.2) {
        pick(rng, &[0.0, 1.0, 0.5])
    } else {
        rng.uniform(-0.4, 1.4)
    }
}

fn gen_dom(rng: &mut Rng, g: &Geo) -> DomIn {
    match rng.below(4) {
        0 | 1 => DomIn::Step,
        2 => DomIn::Natural,
        _ => {
            let a = rng.uniform(-0.2, 0.6);
            let c = rng.uniform(-0.2, 0.6);
            let w = g.d[2] - g.d[0];
            let h = g.d[3] - g.d[1];
            DomIn::Explicit([
                g.d[0] + a * w,
                g.d[1] + c * h,
                g.d[0] + (a + rng.uniform(0.2, 0.8)) * w,
                g.d[1] + (c + rng.uniform(0.2, 0.8)) * h,
            ])
        }
    }
}

fn gen_bspline_curve(rng: &mut Rng, g: &Geo, height: f64) -> BSplineCurveIn {
    let p = 1 + rng.below(3) as usize;
    let n1 = p + 1 + rng.below(3) as usize;
    let rational = rng.chance(0.25);
    let cpts = (0..n1)
        .map(|_| {
            let q = g.at(rng.uniform(0.1, 0.9), rng.uniform(0.1, 0.9), rng.uniform(-height, height));
            let w = if rational { Some(rng.uniform(0.5, 2.0)) } else { None };
            [Some(q[0]), Some(q[1]), Some(q[2]), w]
        })
        .collect();
    let interior = n1 - p - 1;
    let mut knots = vec![0.0; p + 1];
    for i in 0..interior {
        knots.push((i + 1) as f64 / (interior + 1) as f64);
    }
    knots.extend(vec![1.0; p + 1]);
    BSplineCurveIn {
        dim: 3,
        p,
        cpts,
        knots,
    }
}

fn gen_curve(rng: &mut Rng, g: &Geo) -> CurveIn {
    if rng.chance(0.5) {
        let h = if rng.chance(0.5) { 0.0 } else { rng.uniform(-1.0, 1.0) };
        let a = g.at(gen_rel(rng), gen_rel(rng), h);
        let mut b = g.at(gen_rel(rng), gen_rel(rng), if rng.chance(0.5) { h } else { rng.uniform(-1.0, 1.0) });
        if a == b {
            b[0] += 1.0;
        }
        CurveIn::Segment { a, b }
    } else {
        let h = if rng.chance(0.4) { 0.0 } else { rng.uniform(0.0, 0.5) };
        CurveIn::BSpline(gen_bspline_curve(rng, g, h))
    }
}

fn gen_other(rng: &mut Rng, m: &MakeIn, g: &Geo) -> SurfaceIn {
    if rng.chance(0.15) {
        // a bilinear patch near the plane (not an SmPlane)
        let net = (0..2)
            .map(|i| {
                (0..2)
                    .map(|j| {
                        let q = g.at(f64::from(i), f64::from(j), 0.0);
                        [Some(q[0]), Some(q[1]), Some(q[2]), None]
                    })
                    .collect()
            })
            .collect();
        return SurfaceIn::BSpline(BSplineSurfaceIn {
            p: 1,
            q: 1,
            net,
            u: vec![0.0, 0.0, 1.0, 1.0],
            v: vec![0.0, 0.0, 1.0, 1.0],
        });
    }
    let make = match rng.below(5) {
        0 => m.clone(),
        1 | 2 => {
            // coplanar, shifted / scaled domain
            let (o, x, y) = (g.o, g.x, g.y);
            let mut d = g.d;
            let su = (d[2] - d[0]) * rng.uniform(-1.2, 1.2);
            let sv = (d[3] - d[1]) * rng.uniform(-1.2, 1.2);
            d = [d[0] + su, d[1] + sv, d[2] + su * rng.uniform(0.5, 1.5), d[3] + sv];
            if d[2] <= d[0] {
                d[2] = d[0] + 1.0;
            }
            let (x, y) = if rng.chance(0.3) { (y, [-x[0], -x[1], -x[2]]) } else { (x, y) };
            MakeIn::Bounded {
                o,
                x,
                y,
                scale: g.s,
                domain: d,
            }
        }
        3 => {
            // offset or tilted
            let z = g.z();
            let h = if rng.chance(0.5) { 1e-8 } else { rng.uniform(-1.0, 1.0) };
            let o = [g.o[0] + h * z[0], g.o[1] + h * z[1], g.o[2] + h * z[2]];
            let tilt = if rng.chance(0.5) { 0.0 } else { rng.uniform(-0.2, 0.2) };
            let x = norm([g.x[0] + tilt * z[0], g.x[1] + tilt * z[1], g.x[2] + tilt * z[2]]);
            MakeIn::Bounded {
                o,
                x,
                y: g.y,
                scale: g.s,
                domain: g.d,
            }
        }
        _ => gen_make(rng),
    };
    SurfaceIn::Plane { make }
}

fn gen_op(rng: &mut Rng, m: &MakeIn, g: &Geo) -> OpIn {
    let r = rng.below(27);
    match r {
        0 => OpIn::State,
        1 | 2 => {
            let hu = rng.below(4) as usize;
            let hv = rng.below(4) as usize;
            let upper = hu <= hv && rng.chance(0.3);
            OpIn::Evaluate {
                uv: g.uv(rng),
                hu,
                hv,
                upper,
            }
        }
        3 => OpIn::EvalPoint { uv: g.uv(rng) },
        4 => OpIn::EvalFast { uv: g.uv(rng) },
        5 => OpIn::Normal { uv: g.uv(rng) },
        6 => OpIn::Project {
            p: g.at(gen_rel(rng), gen_rel(rng), rng.uniform(-3.0, 3.0)),
        },
        7 => OpIn::Queries { uv: g.uv(rng) },
        8 => OpIn::KindOf {
            t: pick(rng, &[15011, 15002, 15001, 15013, 1, 0, 3]),
        },
        9 => OpIn::Adjust { dom: gen_dom(rng, g) },
        11 => OpIn::Reparam {
            dom: DomIn::Explicit(gen_domain(rng)),
        },
        12 => OpIn::Toggle,
        13 => OpIn::Rebuild,
        14 | 15 => {
            let sop = pick(rng, &[3u8, 5, 0, 4, 1]);
            let h = if rng.chance(0.3) { 0.0 } else { rng.uniform(-2.0, 2.0) };
            OpIn::Drop {
                dom: gen_dom(rng, g),
                sop,
                p: g.at(gen_rel(rng), gen_rel(rng), h),
                tol: pick(rng, &[1e-6, 1e-3, 0.5, 3.0]),
                target: rng.chance(0.3).then(|| rng.uniform(0.0, 3.0)),
            }
        }
        16 | 17 => {
            let p = g.at(gen_rel(rng), gen_rel(rng), if rng.chance(0.3) { 0.0 } else { rng.uniform(-3.0, 3.0) });
            let v = if rng.chance(0.3) {
                // in the plane
                let a = rng.uniform(-1.0, 1.0);
                let c = rng.uniform(-1.0, 1.0);
                [
                    a * g.x[0] + c * g.y[0],
                    a * g.x[1] + c * g.y[1],
                    a * g.x[2] + c * g.y[2],
                ]
            } else {
                unit_dir(rng)
            };
            let v = if v.iter().all(|c| c.abs() < 1e-3) { g.z() } else { v };
            OpIn::Line {
                dom: gen_dom(rng, g),
                p,
                v,
                ivl: rng.chance(0.4).then(|| {
                    let a = rng.uniform(-5.0, 2.0);
                    [a, a + rng.uniform(0.5, 8.0)]
                }),
                ray: rng.chance(0.25),
                tol: pick(rng, &[1e-6, 1e-3, 0.5]),
            }
        }
        18 => {
            let h = if rng.chance(0.5) { 0.0 } else { rng.uniform(-1.0, 1.0) };
            OpIn::TrimLine {
                dom: gen_dom(rng, g),
                a: g.at(gen_rel(rng), gen_rel(rng), h),
                b: g.at(gen_rel(rng), gen_rel(rng), h),
                tol: pick(rng, &[0.0, 1e-6, 0.1]),
            }
        }
        19 => {
            let v_dir = rng.chance(0.5);
            let (lo, hi) = if v_dir { (g.d[1], g.d[3]) } else { (g.d[0], g.d[2]) };
            OpIn::Iso {
                v_dir,
                iso: lo + rng.uniform(-0.2, 1.2) * (hi - lo),
                domain: rng.chance(0.3).then(|| gen_domain(rng)),
                want_uv: rng.chance(0.5),
            }
        }
        20 | 21 => {
            let curve = gen_curve(rng, g);
            OpIn::DropCurve {
                dom: gen_dom(rng, g),
                curve,
                ivl: rng.chance(0.3).then(|| {
                    let a = rng.uniform(0.0, 0.4);
                    [a, a + rng.uniform(0.2, 0.6)]
                }),
                tol: pick(rng, &[1e-6, 1e-3, 0.3, 2.0]),
                keep_all: rng.chance(0.5),
                creating: rng.chance(0.3),
            }
        }
        22 | 23 => OpIn::Coincidence {
            other: gen_other(rng, m, g),
            tol: pick(rng, &[1e-6, 1e-3, 0.1]),
            whole: rng.chance(0.4),
        },
        24 => OpIn::Eq {
            other: if rng.chance(0.5) { m.clone() } else { gen_make(rng) },
        },
        10 => OpIn::MakeNurb,
        25 => {
            if rng.chance(0.5) {
                OpIn::Copy
            } else {
                OpIn::Inherited {
                    v: if rng.chance(0.5) { g.x } else { unit_dir(rng) },
                }
            }
        }
        _ => {
            if rng.chance(0.15) {
                // a quadratic tangent to the line at its start: a graze
                let p0 = g.at(gen_rel(rng), gen_rel(rng), 0.0);
                let p1 = g.at(gen_rel(rng), gen_rel(rng), 0.0);
                let p2 = g.at(gen_rel(rng), gen_rel(rng), rng.uniform(-1.0, 1.0));
                let mut l1 = [2.0 * p1[0] - p0[0], 2.0 * p1[1] - p0[1], 2.0 * p1[2] - p0[2]];
                if l1 == p0 {
                    l1[0] += 1.0;
                }
                let cp = |q: [f64; 3]| [Some(q[0]), Some(q[1]), Some(q[2]), None];
                OpIn::Grazing {
                    curve: CurveIn::BSpline(BSplineCurveIn {
                        dim: 3,
                        p: 2,
                        cpts: vec![cp(p0), cp(p1), cp(p2)],
                        knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                    }),
                    t: 0.0,
                    line: [p0, l1],
                    s: 0.0,
                }
            } else if rng.chance(0.4) {
                let c = gen_curve(rng, g);
                let l0 = g.at(gen_rel(rng), gen_rel(rng), 0.0);
                let mut l1 = g.at(gen_rel(rng), gen_rel(rng), 0.0);
                if l0 == l1 {
                    l1[0] += 1.0;
                }
                OpIn::Grazing {
                    curve: c,
                    t: rng.uniform(0.0, 1.0),
                    line: [l0, l1],
                    s: rng.uniform(0.0, 1.0),
                }
            } else if rng.chance(0.5) {
                OpIn::Reverse {
                    v_dir: rng.chance(0.5),
                }
            } else {
                OpIn::Swap
            }
        }
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let make = gen_make(rng);
    let g = Geo::of(&make);
    let n = 1 + rng.below(5) as usize;
    // A NURB upstream makes lazily in a const method (or a copy) stays with the plane,
    // and the port keeps it too, so ToggleSwapUVBit (which leaves the NURB alone) and
    // operator== (which compares NURBs) may come anywhere in the program.
    let ops = (0..n).map(|_| gen_op(rng, &make, &g)).collect();
    Inputs { make, ops }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.plane_p1"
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
mod result_breps_tests {
    use super::*;

    fn case(make: &Value) -> Case {
        Case {
            unit: "surface.plane_p1".into(),
            name: "result_breps".into(),
            source: crate::CaseSource::Inline,
            inputs: serde_json::json!({ "make": make, "ops": [] }),
        }
    }

    /// A bounded plane draws as a one-face sheet.
    #[test]
    fn result_breps_bounded_plane_is_a_one_face_sheet() {
        let make = serde_json::json!({
            "kind": "bounded",
            "o": [0.0, 0.0, 0.0],
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "scale": [1.0, 1.0],
            "domain": [0.0, 0.0, 2.0, 3.0],
        });
        let (_, bodies) = result_breps(&case(&make)).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].0, "plane");
        assert_eq!(bodies[0].1.faces().len(), 1);
    }

    /// A plane from a normal has the essentially infinite domain: it cannot be drawn.
    #[test]
    fn result_breps_unbounded_plane_cannot_be_drawn() {
        let make = serde_json::json!({ "kind": "normal", "o": [0.0, 0.0, 0.0], "n": [0.0, 0.0, 1.0] });
        let e = result_breps(&case(&make)).err().unwrap();
        assert!(e.0.contains("cannot be drawn"), "{e}");
    }
}

#[cfg(test)]
mod reparam_origin_tests {
    use super::*;

    /// Rows that moved when `Reparameterize` started moving the origin (WR-41): each
    /// is a program with a reparameterisation onto a new domain.
    const MOVED: [&str; 24] = [
        "gen0065", "gen0082", "gen0225", "gen0329", "gen0360", "gen0389", "gen0398", "gen0450",
        "gen0694", "gen0850", "gen0858", "gen0891", "gen0897", "gen0907", "gen0913", "gen1006",
        "gen1012", "gen1028", "gen1054", "gen1105", "gen1112", "gen1216", "gen1245", "gen1338",
    ];

    /// The largest distance between the analytic plane and its NURB, and the largest
    /// coordinate involved, at three corners of the plane's domain. Both are affine in
    /// (u, v), so agreement at three non-collinear points is agreement everywhere.
    fn corner_gap(a: &Plane) -> Option<(f64, f64)> {
        let w = a.base_with_nurb().ok()?;
        let d = a.step_uv_domain();
        let mut gap = 0.0f64;
        let mut size = a.position().origin().length();
        for uv in [d.evaluate(0.0, 0.0), d.evaluate(1.0, 0.0), d.evaluate(0.0, 1.0)] {
            let n = w.evaluate_point(uv).ok()?;
            gap = gap.max(a.evaluate_point(uv).distance(n));
            size = size.max(n.length());
        }
        Some((gap, size))
    }

    /// Relative agreement: a few ulps of the largest coordinate.
    fn agrees(gap: f64, size: f64) -> bool {
        gap <= 1e-14 * (1.0 + size)
    }

    /// Replays every generated program: after each reparameterisation onto a new
    /// domain, a plane that agreed with its NURB still does. Upstream's release build
    /// leaves the origin where it was, which translates every point of the analytic
    /// plane by the whole origin move. The moved rows are all such programs.
    #[test]
    fn reparameterized_planes_stay_on_their_nurb() {
        let ctx = CaseContext {
            root: crate::case::repo_root(),
            seeds: MIN_GENERATED,
        };
        let k = Kernel::default();
        let mut checked = Vec::new();
        for c in ctx.generated_cases("surface.plane_p1", |rng| Runner.generate(rng)) {
            let i: Inputs = c.parse().unwrap();
            let Ok(Ok(mut a)) = rust_make(&i.make) else {
                continue;
            };
            let mut o = Vec::new();
            for op in &i.ops {
                if let OpIn::Reparam { dom } = op {
                    let d = dom_of(&a, *dom);
                    let before = a.clone();
                    if a.reparameterize(&d).is_err() || d == before.step_uv_domain() {
                        continue;
                    }
                    // A plane already off its NURB (earlier ops) proves nothing here.
                    let Some((pre, pre_size)) = corner_gap(&before) else {
                        continue;
                    };
                    if !agrees(pre, pre_size) {
                        continue;
                    }
                    let (gap, size) = corner_gap(&a).unwrap();
                    assert!(agrees(gap, size), "{}: gap {gap:e} at size {size:e}", c.name);
                    let moved = a.position().origin().distance(before.position().origin());
                    checked.push((c.name.clone(), moved));
                    continue;
                }
                if rust_op(&k, op, &mut a, &mut o).is_err() {
                    break;
                }
            }
        }
        assert!(checked.len() >= 100, "only {} reparameterisations", checked.len());
        for name in MOVED {
            assert!(
                checked.iter().any(|(n, moved)| n == name && *moved > 0.5),
                "{name}: no checked reparameterisation that moves the origin"
            );
        }
    }
}
